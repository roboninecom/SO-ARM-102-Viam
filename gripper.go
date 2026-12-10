package soarm102

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"soarm102/internal/calib"
)

// Gripper is the model of the SO-ARM 102 parallel gripper: servo 6, a classic STS3215.
var Gripper = resource.NewModel("robonine", "so-arm102", "gripper")

const (
	defaultGripperID        = 6
	defaultGripperSpeedDegS = 180.0
	defaultGripForcePercent = 50
	// MaxWidthMM is the jaw opening at full travel, from the SO-ARM 102 specifications.
	MaxWidthMM = 85.0
	// Jaw dimensions from the SO-ARM102 jaw meshes, in mm.
	jawLengthMM    = 80.0
	jawHeightMM    = 46.0
	jawThicknessMM = 16.0
	// holdingThresholdMM: closing short of fully closed by more than this means something is in the jaws.
	holdingThresholdMM = 3.0
	// squeezeMM is how far past the contact point the goal is set while holding,
	// so the jaws press on the object without stalling at full closing travel.
	squeezeMM = 3.0
	// wrapMarginCounts is how far past a calibrated end the jaws may read (they overshoot the
	// recorded ends a little) before the reading counts as outside the calibrated travel.
	wrapMarginCounts = 100
)

func init() {
	resource.RegisterComponent(gripper.API, Gripper,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newGripper,
		},
	)
}

// GripperConfig is the gripper's configuration.
type GripperConfig struct {
	// Port is the serial device of the servo bus; the same port as the arm.
	Port     string `json:"port"`
	BaudRate int    `json:"baud_rate,omitempty"`
	// ServoID of the gripper servo. Default 6.
	ServoID int `json:"servo_id,omitempty"`
	// ClosedPosition and OpenPosition are raw servo counts with the jaws closed and fully open.
	// Record them with DoCommand calibrate_closed and calibrate_open.
	ClosedPosition *int `json:"closed_position,omitempty"`
	OpenPosition   *int `json:"open_position,omitempty"`
	// GripForcePercent caps the servo torque while grabbing, 1-100. Default 50.
	GripForcePercent int `json:"grip_force_percent,omitempty"`
	// SpeedDegsPerSec of the servo. Default 180.
	SpeedDegsPerSec float64 `json:"speed_degs_per_sec,omitempty"`
	// AccelDegsPerSec2 is how fast the servo ramps up to speed and back down. Default 1000.
	AccelDegsPerSec2 float64 `json:"acceleration_degs_per_sec_per_sec,omitempty"`
}

const defaultGripperAccelDegS2 = 1000.0

// Validate checks the configuration.
func (cfg *GripperConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Port == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "port")
	}
	if (cfg.ClosedPosition == nil) != (cfg.OpenPosition == nil) {
		return nil, nil, resource.NewConfigValidationError(path, errors.New("set both closed_position and open_position, or neither"))
	}
	if cfg.ClosedPosition != nil {
		if err := checkGripperRange(*cfg.ClosedPosition, *cfg.OpenPosition); err != nil {
			return nil, nil, resource.NewConfigValidationError(path, err)
		}
	}
	if cfg.GripForcePercent < 0 || cfg.GripForcePercent > 100 {
		return nil, nil, resource.NewConfigValidationError(path, errors.New("grip_force_percent must be in 1..100"))
	}
	if cfg.SpeedDegsPerSec < 0 || cfg.SpeedDegsPerSec > maxSpeedDegS {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("speed_degs_per_sec must be in 0..%v", maxSpeedDegS))
	}
	if err := validateAccel(path, cfg.AccelDegsPerSec2); err != nil {
		return nil, nil, err
	}
	return nil, nil, nil
}

// checkGripperRange checks a closed/open pair: both on the encoder and far enough apart.
func checkGripperRange(closed, open int) error {
	for _, v := range []int{closed, open} {
		if v < 0 || v >= calib.CountsPerRev {
			return fmt.Errorf("gripper positions must be in 0..%d, got %d", calib.CountsPerRev-1, v)
		}
	}
	if absInt(open-closed) < 50 {
		return errors.New("open_position and closed_position are too close; recalibrate")
	}
	return nil
}

// checkInTravel rejects a reading outside the calibrated travel. The jaws cannot get there
// unless the travel crosses the encoder wrap (4095 to 0), where the calibrated range runs the
// wrong way round and a move would drive the jaws the long way into their stop.
func checkInTravel(raw, closed, open int) error {
	lo, hi := min(closed, open), max(closed, open)
	if raw < lo-wrapMarginCounts || raw > hi+wrapMarginCounts {
		return fmt.Errorf("gripper reads %d, outside its calibrated travel %d..%d: the travel crosses "+
			"the encoder wrap (4095 to 0). Shift the servo's position offset so the whole travel reads "+
			"inside 0..4095 (cmd/findstop -shift), then recalibrate", raw, lo, hi)
	}
	return nil
}

type soArm102Gripper struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	drv    *driver
	opMgr  *operation.SingleOperationManager
	force  int // per mille
	moving atomic.Bool

	mu         sync.Mutex
	closed     int
	open       int
	calibrated bool
	holding    bool
}

func newGripper(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	conf, err := resource.NativeConfig[*GripperConfig](rawConf)
	if err != nil {
		return nil, err
	}
	return NewGripper(ctx, deps, rawConf.ResourceName(), *conf, logger)
}

// NewGripper creates an SO-ARM 102 gripper on a real servo bus.
func NewGripper(
	ctx context.Context, _ resource.Dependencies, name resource.Name, conf GripperConfig, logger logging.Logger,
) (gripper.Gripper, error) {
	baud := conf.BaudRate
	if baud == 0 {
		baud = defaultBaudRate
	}
	id := conf.ServoID
	if id == 0 {
		id = defaultGripperID
	}
	chain, err := newFeetechChain(ctx, conf.Port, baud, []int{id}, logger)
	if err != nil {
		return nil, err
	}
	return newGripperWithChain(name, conf, chain, logger), nil
}

func newGripperWithChain(name resource.Name, conf GripperConfig, chain servoChain, logger logging.Logger) *soArm102Gripper {
	speed := conf.SpeedDegsPerSec
	if speed == 0 {
		speed = defaultGripperSpeedDegS
	}
	force := conf.GripForcePercent
	if force == 0 {
		force = defaultGripForcePercent
	}
	g := &soArm102Gripper{
		name:   name,
		logger: logger,
		drv:    newDriver(chain, 1, speed, logger),
		opMgr:  operation.NewSingleOperationManager(),
		force:  force * 10,
	}
	chain.SetAcceleration(accelUnits(conf.AccelDegsPerSec2, defaultGripperAccelDegS2))
	if conf.ClosedPosition != nil {
		g.closed, g.open, g.calibrated = *conf.ClosedPosition, *conf.OpenPosition, true
	} else {
		logger.Warn("gripper is not calibrated; run DoCommand calibrate_closed and calibrate_open, then add the values to the config")
	}
	return g
}

func (g *soArm102Gripper) Name() resource.Name {
	return g.name
}

func (g *soArm102Gripper) limits() (closed, open int, err error) {
	g.mu.Lock()
	defer g.mu.Unlock()
	if !g.calibrated {
		return 0, 0, errors.New("gripper is not calibrated; see DoCommand calibrate_closed and calibrate_open")
	}
	return g.closed, g.open, nil
}

// countsPerMM is the servo travel per millimetre of jaw opening.
func countsPerMM(closed, open int) float64 {
	return float64(open-closed) / MaxWidthMM
}

func (g *soArm102Gripper) widthMM(raw int) (float64, error) {
	closed, open, err := g.limits()
	if err != nil {
		return 0, err
	}
	return float64(raw-closed) / countsPerMM(closed, open), nil
}

// limitsInTravel returns the calibration after checking the jaws read inside it.
func (g *soArm102Gripper) limitsInTravel(ctx context.Context) (closed, open int, err error) {
	closed, open, err = g.limits()
	if err != nil {
		return 0, 0, err
	}
	raw, err := g.drv.positions(ctx)
	if err != nil {
		return 0, 0, err
	}
	return closed, open, checkInTravel(raw[0], closed, open)
}

// Open opens the jaws fully at full torque.
func (g *soArm102Gripper) Open(ctx context.Context, _ map[string]interface{}) error {
	_, open, err := g.limitsInTravel(ctx)
	if err != nil {
		return err
	}
	ctx, done := g.opMgr.New(ctx)
	defer done()
	g.moving.Store(true)
	defer g.moving.Store(false)
	if err := g.drv.chain.SetTorqueLimit(ctx, []int{1000}); err != nil {
		return err
	}
	g.mu.Lock()
	g.holding = false
	g.mu.Unlock()
	_, err = g.drv.moveTo(ctx, []int{open}, g.drv.speed)
	return err
}

// Grab closes the jaws with limited torque. It returns true when they stopped on an object.
func (g *soArm102Gripper) Grab(ctx context.Context, _ map[string]interface{}) (bool, error) {
	closed, open, err := g.limitsInTravel(ctx)
	if err != nil {
		return false, err
	}
	ctx, done := g.opMgr.New(ctx)
	defer done()
	g.moving.Store(true)
	defer g.moving.Store(false)
	if err := g.drv.chain.SetTorqueLimit(ctx, []int{g.force}); err != nil {
		return false, err
	}
	final, err := g.drv.moveTo(ctx, []int{closed}, g.drv.speed)
	if err != nil {
		return false, err
	}
	cpm := countsPerMM(closed, open)
	width := float64(final[0]-closed) / cpm
	holding := width > holdingThresholdMM
	if holding {
		// Press a little past the contact point instead of stalling against full closing travel.
		squeeze := final[0] - int(math.Round(squeezeMM*cpm))
		if err := g.drv.setGoals(ctx, []int{squeeze}, []int{g.drv.speed}); err != nil {
			return false, err
		}
	}
	g.mu.Lock()
	g.holding = holding
	g.mu.Unlock()
	return holding, nil
}

func (g *soArm102Gripper) IsHoldingSomething(ctx context.Context, _ map[string]interface{}) (gripper.HoldingStatus, error) {
	raw, err := g.drv.positions(ctx)
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	width, err := g.widthMM(raw[0])
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	g.mu.Lock()
	// The last grab stopped on an object, and the jaws have not since closed fully (it slipped out).
	holding := g.holding && width > holdingThresholdMM
	g.mu.Unlock()
	return gripper.HoldingStatus{IsHoldingSomething: holding, Meta: map[string]interface{}{"width_mm": width}}, nil
}

func (g *soArm102Gripper) Stop(ctx context.Context, _ map[string]interface{}) error {
	g.opMgr.CancelRunning(ctx)
	return g.drv.holdHere(ctx)
}

func (g *soArm102Gripper) IsMoving(context.Context) (bool, error) {
	return g.moving.Load(), nil
}

// jawsGeometry is a box around both jaws at the given opening, in the gripper frame: origin
// between the fingertips, +Z pointing out of the jaws, jaws opening along Y.
func jawsGeometry(widthMM float64) (spatialmath.Geometry, error) {
	return spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{Z: -jawLengthMM / 2}),
		r3.Vector{X: jawHeightMM, Y: widthMM + 2*jawThicknessMM, Z: jawLengthMM},
		"jaws",
	)
}

func (g *soArm102Gripper) Geometries(ctx context.Context, _ map[string]interface{}) ([]spatialmath.Geometry, error) {
	width := MaxWidthMM
	if raw, err := g.drv.positions(ctx); err == nil {
		if w, err := g.widthMM(raw[0]); err == nil {
			width = min(max(w, 0), MaxWidthMM)
		}
	}
	box, err := jawsGeometry(width)
	if err != nil {
		return nil, err
	}
	return []spatialmath.Geometry{box}, nil
}

// Kinematics is a zero-DoF model with the jaws fully open, the largest space they can take.
func (g *soArm102Gripper) Kinematics(context.Context) (referenceframe.Model, error) {
	box, err := jawsGeometry(MaxWidthMM)
	if err != nil {
		return nil, err
	}
	return gripper.MakeModel(g.name.ShortName(), []spatialmath.Geometry{box})
}

func (g *soArm102Gripper) CurrentInputs(context.Context) ([]referenceframe.Input, error) {
	return []referenceframe.Input{}, nil
}

func (g *soArm102Gripper) GoToInputs(context.Context, ...[]referenceframe.Input) error {
	return nil
}

func (g *soArm102Gripper) Status(ctx context.Context) (map[string]interface{}, error) {
	g.drv.mu.Lock()
	tel, err := g.drv.chain.Telemetry(ctx)
	torqueOn := g.drv.torqueOn
	g.drv.mu.Unlock()
	if err != nil {
		return nil, err
	}
	out := map[string]interface{}{
		"id":            tel[0].ID,
		"model":         tel[0].Model,
		"raw_position":  tel[0].Raw,
		"temperature_c": tel[0].Temperature,
		"voltage_v":     tel[0].Voltage,
		"load_permille": tel[0].Load,
		"torque_on":     torqueOn,
		"is_moving":     g.moving.Load(),
	}
	if tel[0].Flags != "" {
		out["status_flags"] = tel[0].Flags
	}
	if w, err := g.widthMM(tel[0].Raw); err == nil {
		out["width_mm"] = w
	}
	return out, nil
}

// DoCommand supports:
//
//	{"command": "status"}
//	{"command": "torque", "enabled": false}
//	{"command": "calibrate_closed"}  record the present position as closed (close the jaws by hand first)
//	{"command": "calibrate_open"}    record the present position as fully open
//	{"command": "set_width", "width_mm": 40}
func (g *soArm102Gripper) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	name, _ := cmd["command"].(string)
	switch name {
	case "status":
		return g.Status(ctx)
	case "torque":
		enabled, ok := cmd["enabled"].(bool)
		if !ok {
			return nil, errors.New(`torque needs "enabled": true or false`)
		}
		if !enabled {
			g.opMgr.CancelRunning(ctx)
		}
		if err := g.drv.setTorque(ctx, enabled); err != nil {
			return nil, err
		}
		return map[string]interface{}{"torque_on": enabled}, nil
	case "calibrate_closed", "calibrate_open":
		raw, err := g.drv.positions(ctx)
		if err != nil {
			return nil, err
		}
		g.mu.Lock()
		defer g.mu.Unlock()
		if name == "calibrate_closed" {
			g.closed = raw[0]
		} else {
			g.open = raw[0]
		}
		// Usable straight away once both ends are recorded and far enough apart.
		g.calibrated = checkGripperRange(g.closed, g.open) == nil
		return map[string]interface{}{
			"closed_position": g.closed,
			"open_position":   g.open,
			"calibrated":      g.calibrated,
			"note":            "add closed_position and open_position to the gripper config to keep them",
		}, nil
	case "set_width":
		width, ok := cmd["width_mm"].(float64)
		if !ok || width < 0 || width > MaxWidthMM {
			return nil, fmt.Errorf("set_width needs width_mm in 0..%v", MaxWidthMM)
		}
		closed, open, err := g.limitsInTravel(ctx)
		if err != nil {
			return nil, err
		}
		ctx, done := g.opMgr.New(ctx)
		defer done()
		g.moving.Store(true)
		defer g.moving.Store(false)
		if err := g.drv.chain.SetTorqueLimit(ctx, []int{1000}); err != nil {
			return nil, err
		}
		goal := closed + int(math.Round(width*countsPerMM(closed, open)))
		final, err := g.drv.moveTo(ctx, []int{goal}, g.drv.speed)
		if err != nil {
			return nil, err
		}
		w, _ := g.widthMM(final[0])
		return map[string]interface{}{"width_mm": w}, nil
	default:
		return nil, fmt.Errorf("unknown command %q; supported: status, torque, calibrate_closed, calibrate_open, set_width", name)
	}
}

func (g *soArm102Gripper) Close(ctx context.Context) error {
	g.opMgr.CancelRunning(ctx)
	return g.drv.chain.Close()
}
