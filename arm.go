// Package soarm102 implements Viam components for the Robonine SO-ARM 102 robot arm.
package soarm102

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"

	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan/armplanning"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"soarm102/internal/calib"
)

// Arm is the model of the SO-ARM 102 follower arm: joints 1-5, without the gripper.
var Arm = resource.NewModel("robonine", "so-arm102", "arm")

const (
	numJoints        = 5
	defaultBaudRate  = 1_000_000
	defaultSpeedDegS = 60.0
	maxSpeedDegS     = 400.0
	// defaultAccelDegS2 ramps moves up to speed instead of starting at full speed.
	defaultAccelDegS2 = 500.0
	// maxAccelDegS2 is the servo's largest acceleration setting, 254 units of 100 counts/s².
	maxAccelDegS2  = 254 * accelUnitDegS2
	accelUnitDegS2 = 100 * 360.0 / calib.CountsPerRev
)

// JointNames are the arm joints in kinematic order, named as in the LeRobot SO-ARM 102 plugin.
// defaultDirections are the SO-ARM 102 follower's servo directions: the shoulder lift and elbow
// servos count against the kinematic angle.
var defaultDirections = [numJoints]int{1, -1, -1, 1, 1}

var JointNames = []string{"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"}

func init() {
	resource.RegisterComponent(arm.API, Arm,
		resource.Registration[arm.Arm, *Config]{
			Constructor: newArm,
		},
	)
}

// Config is the arm's configuration.
type Config struct {
	// Port is the serial device of the servo bus, for example /dev/ttyACM0.
	Port string `json:"port"`
	// BaudRate of the servo bus. Default 1000000.
	BaudRate int `json:"baud_rate,omitempty"`
	// ServoIDs of joints 1-5. Default [1, 2, 3, 4, 5].
	ServoIDs []int `json:"servo_ids,omitempty"`
	// JointDirections is +1 or -1 per joint, the sign between raw counts and the kinematic angle.
	// Default defaultDirections, measured on the SO-ARM 102 follower.
	JointDirections []int `json:"joint_directions,omitempty"`
	// ZeroPositions is the raw count per joint at 0 rad in the kinematics. Default 2048,
	// which is what DoCommand set_zero calibrates the servos to.
	ZeroPositions []int `json:"zero_positions,omitempty"`
	// SpeedDegsPerSec is the default speed of the fastest joint in a move. Default 60.
	SpeedDegsPerSec float64 `json:"speed_degs_per_sec,omitempty"`
	// AccelDegsPerSec2 is how fast each joint ramps up to speed and back down. Default 500.
	AccelDegsPerSec2 float64 `json:"acceleration_degs_per_sec_per_sec,omitempty"`
}

// accelUnits converts an acceleration in °/s² to the servo register, falling back to def.
func accelUnits(degS2, def float64) int {
	if degS2 == 0 {
		degS2 = def
	}
	return min(254, max(1, int(math.Round(degS2/accelUnitDegS2))))
}

func validateAccel(path string, degS2 float64) error {
	if degS2 < 0 || degS2 > maxAccelDegS2 {
		return resource.NewConfigValidationError(path,
			fmt.Errorf("acceleration_degs_per_sec_per_sec must be in 0..%.0f", maxAccelDegS2))
	}
	return nil
}

// Validate checks the configuration.
func (cfg *Config) Validate(path string) ([]string, []string, error) {
	if cfg.Port == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "port")
	}
	for name, n := range map[string]int{
		"servo_ids": len(cfg.ServoIDs), "joint_directions": len(cfg.JointDirections), "zero_positions": len(cfg.ZeroPositions),
	} {
		if n != 0 && n != numJoints {
			return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("%s needs %d entries, got %d", name, numJoints, n))
		}
	}
	for _, d := range cfg.JointDirections {
		if d != 1 && d != -1 {
			return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("joint_directions entries must be 1 or -1, got %d", d))
		}
	}
	if cfg.SpeedDegsPerSec < 0 || cfg.SpeedDegsPerSec > maxSpeedDegS {
		return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("speed_degs_per_sec must be in 0..%v", maxSpeedDegS))
	}
	if err := validateAccel(path, cfg.AccelDegsPerSec2); err != nil {
		return nil, nil, err
	}
	return nil, nil, nil
}

type soArm102 struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	model  referenceframe.Model
	drv    *driver
	opMgr  *operation.SingleOperationManager
	moving atomic.Bool

	// mu guards joints (set_zero rewrites them), manualMode and manualTimer.
	mu         sync.Mutex
	joints     []calib.Joint
	manualMode bool
	// manualTimer ends a manual mode entered for a limited time.
	manualTimer *time.Timer
}

func newArm(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (arm.Arm, error) {
	conf, err := resource.NativeConfig[*Config](rawConf)
	if err != nil {
		return nil, err
	}
	return NewArm(ctx, deps, rawConf.ResourceName(), *conf, logger)
}

// NewArm creates an SO-ARM 102 arm on a real servo bus.
func NewArm(ctx context.Context, _ resource.Dependencies, name resource.Name, conf Config, logger logging.Logger) (arm.Arm, error) {
	baud := conf.BaudRate
	if baud == 0 {
		baud = defaultBaudRate
	}
	ids := conf.ServoIDs
	if len(ids) == 0 {
		ids = []int{1, 2, 3, 4, 5}
	}
	chain, err := newFeetechChain(ctx, conf.Port, baud, ids, logger)
	if err != nil {
		return nil, err
	}
	a, err := newArmWithChain(name, conf, chain, logger)
	if err != nil {
		return nil, errors.Join(err, chain.Close())
	}
	return a, nil
}

func newArmWithChain(name resource.Name, conf Config, chain servoChain, logger logging.Logger) (*soArm102, error) {
	model, err := armModel()
	if err != nil {
		return nil, fmt.Errorf("load kinematics: %w", err)
	}
	limits := model.DoF()
	if len(limits) != numJoints {
		return nil, fmt.Errorf("kinematics has %d joints, expected %d", len(limits), numJoints)
	}
	joints := make([]calib.Joint, numJoints)
	for i := range joints {
		j := calib.Joint{Name: JointNames[i], Zero: calib.Center, Direction: defaultDirections[i], Lower: limits[i].Min, Upper: limits[i].Max}
		if len(conf.ZeroPositions) == numJoints {
			j.Zero = conf.ZeroPositions[i]
		}
		if len(conf.JointDirections) == numJoints {
			j.Direction = conf.JointDirections[i]
		}
		if err := j.Validate(); err != nil {
			// A wrong calibration must not stop the arm from coming up: set_zero is how it is fixed.
			logger.Warnf("%v", err)
		}
		joints[i] = j
	}
	speed := conf.SpeedDegsPerSec
	if speed == 0 {
		speed = defaultSpeedDegS
	}
	chain.SetAcceleration(accelUnits(conf.AccelDegsPerSec2, defaultAccelDegS2))
	return &soArm102{
		name:   name,
		logger: logger,
		model:  model,
		joints: joints,
		drv:    newDriver(chain, numJoints, speed, logger),
		opMgr:  operation.NewSingleOperationManager(),
	}, nil
}

func (a *soArm102) Name() resource.Name {
	return a.name
}

func (a *soArm102) JointPositions(ctx context.Context, _ map[string]interface{}) ([]referenceframe.Input, error) {
	raw, err := a.drv.positions(ctx)
	if err != nil {
		return nil, err
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	out := make([]referenceframe.Input, numJoints)
	for i, j := range a.joints {
		out[i] = j.ToRadians(raw[i])
	}
	return out, nil
}

func (a *soArm102) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return a.JointPositions(ctx, nil)
}

func (a *soArm102) EndPosition(ctx context.Context, _ map[string]interface{}) (spatialmath.Pose, error) {
	inputs, err := a.JointPositions(ctx, nil)
	if err != nil {
		return nil, err
	}
	return a.model.Transform(inputs)
}

func (a *soArm102) MoveToPosition(ctx context.Context, pose spatialmath.Pose, _ map[string]interface{}) error {
	if err := a.checkNotManual(); err != nil {
		return err
	}
	return armplanning.MoveArm(ctx, a.logger, a, pose)
}

func (a *soArm102) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, _ map[string]interface{}) error {
	return a.MoveThroughJointPositions(ctx, [][]referenceframe.Input{positions}, nil, nil)
}

func (a *soArm102) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return a.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

func (a *soArm102) MoveThroughJointPositions(
	ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, _ map[string]any,
) error {
	if err := a.checkNotManual(); err != nil {
		return err
	}
	// Check every waypoint before moving at all.
	goals := make([][]int, len(positions))
	for i, p := range positions {
		g, err := a.toCounts(p)
		if err != nil {
			return fmt.Errorf("waypoint %d: %w", i, err)
		}
		goals[i] = g
	}
	speed := a.drv.speed
	if options != nil && options.MaxVelRads > 0 {
		speed = max(1, min(speed, calib.RadiansToCounts(options.MaxVelRads)))
	}

	ctx, done := a.opMgr.New(ctx)
	defer done()
	a.moving.Store(true)
	defer a.moving.Store(false)
	for _, g := range goals {
		if _, err := a.drv.moveTo(ctx, g, speed); err != nil {
			return err
		}
	}
	return nil
}

func (a *soArm102) MoveThroughJointPositionsStreamed(
	ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, _ map[string]interface{},
) error {
	if err := a.checkNotManual(); err != nil {
		return err
	}
	ctx, done := a.opMgr.New(ctx)
	defer done()
	a.moving.Store(true)
	defer a.moving.Store(false)

	var (
		start   time.Time
		prev    []int
		prevT   time.Duration
		started bool
	)
	for {
		var batch []arm.TrajectoryPoint
		var ok bool
		// Wait for the next batch, or for Stop or the caller to cancel the move.
		select {
		case batch, ok = <-batches:
		case <-ctx.Done():
			return a.drv.stopWith(ctx.Err())
		}
		if !ok {
			break
		}
		for _, p := range batch {
			goal, err := a.toCounts(p.Positions)
			if err != nil {
				return a.drv.stopWith(err)
			}
			if !started {
				// Move to the first point at the default speed, then start the clock.
				if _, err := a.drv.moveTo(ctx, goal, a.drv.speed); err != nil {
					return err
				}
				start, prev, prevT, started = time.Now(), goal, p.Time, true
				continue
			}
			dt := (p.Time - prevT).Seconds()
			if dt <= 0 {
				return a.drv.stopWith(fmt.Errorf("trajectory times must increase, got %v after %v", p.Time, prevT))
			}
			speeds := make([]int, numJoints)
			for i := range goal {
				speeds[i] = max(1, int(math.Ceil(math.Abs(float64(goal[i]-prev[i]))/dt)))
			}
			// Send each goal when the previous waypoint is due, with speeds that arrive on time.
			if err := sleepUntil(ctx, start.Add(prevT)); err != nil {
				return a.drv.stopWith(err)
			}
			if err := a.drv.setGoals(ctx, goal, speeds); err != nil {
				return err
			}
			prev, prevT = goal, p.Time
		}
		select {
		case responses <- arm.Response{}:
		case <-ctx.Done():
			return a.drv.stopWith(ctx.Err())
		}
	}
	if !started {
		return nil
	}
	if err := sleepUntil(ctx, start.Add(prevT)); err != nil {
		return a.drv.stopWith(err)
	}
	_, err := a.drv.waitArrived(ctx, prev, 0)
	return err
}

func (a *soArm102) toCounts(positions []referenceframe.Input) ([]int, error) {
	if len(positions) != numJoints {
		return nil, fmt.Errorf("expected %d joint positions, got %d", numJoints, len(positions))
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	goals := make([]int, numJoints)
	for i, j := range a.joints {
		c, err := j.ToCounts(positions[i])
		if err != nil {
			return nil, err
		}
		goals[i] = c
	}
	return goals, nil
}

func (a *soArm102) Stop(ctx context.Context, _ map[string]interface{}) error {
	a.opMgr.CancelRunning(ctx)
	return a.drv.holdHere(ctx)
}

func (a *soArm102) IsMoving(context.Context) (bool, error) {
	return a.moving.Load(), nil
}

func (a *soArm102) Kinematics(context.Context) (referenceframe.Model, error) {
	return a.model, nil
}

func (a *soArm102) Geometries(ctx context.Context, _ map[string]interface{}) ([]spatialmath.Geometry, error) {
	inputs, err := a.JointPositions(ctx, nil)
	if err != nil {
		return nil, err
	}
	gif, err := a.model.Geometries(inputs)
	if err != nil {
		return nil, err
	}
	return gif.Geometries(), nil
}

// Get3DModels returns no meshes yet; the 3D view draws the collision boxes.
func (a *soArm102) Get3DModels(context.Context, map[string]interface{}) (map[string]*commonpb.Mesh, error) {
	return map[string]*commonpb.Mesh{}, nil
}

func (a *soArm102) Properties(context.Context, map[string]interface{}) (arm.Properties, error) {
	return arm.Properties{SupportManualMode: true, SupportCartesianCommands: true}, nil
}

// SetManualMode turns torque off so the arm can be moved by hand, or back on holding the current pose.
// Any call replaces the timer of an earlier timed manual mode.
func (a *soArm102) SetManualMode(ctx context.Context, manualMode bool, enabledFor time.Duration, _ map[string]interface{}) error {
	if !manualMode {
		a.mu.Lock()
		a.stopManualTimerLocked()
		wasManual := a.manualMode
		a.manualMode = false
		a.mu.Unlock()
		if !wasManual {
			return nil
		}
		// Re-enable torque holding wherever the arm was left.
		return a.drv.setTorque(ctx, true)
	}
	a.opMgr.CancelRunning(ctx)
	if err := a.drv.setTorque(ctx, false); err != nil {
		return err
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	a.stopManualTimerLocked()
	a.manualMode = true
	if enabledFor > 0 {
		a.logger.Infof("manual mode for %v", enabledFor)
		var t *time.Timer
		t = time.AfterFunc(enabledFor, func() {
			a.mu.Lock()
			current := a.manualTimer == t
			a.mu.Unlock()
			if !current {
				return // replaced or cancelled after it fired
			}
			ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
			defer cancel()
			if err := a.SetManualMode(ctx, false, 0, nil); err != nil {
				a.logger.Warnf("leave manual mode: %v", err)
			}
		})
		a.manualTimer = t
	}
	return nil
}

func (a *soArm102) stopManualTimerLocked() {
	if a.manualTimer != nil {
		a.manualTimer.Stop()
		a.manualTimer = nil
	}
}

func (a *soArm102) ManualMode(context.Context, map[string]interface{}) (bool, error) {
	a.mu.Lock()
	defer a.mu.Unlock()
	return a.manualMode, nil
}

func (a *soArm102) checkNotManual() error {
	a.mu.Lock()
	defer a.mu.Unlock()
	if a.manualMode {
		return errors.New("arm is in manual mode; call SetManualMode(false) first")
	}
	return nil
}

func (a *soArm102) Status(ctx context.Context) (map[string]interface{}, error) {
	a.drv.mu.Lock()
	tel, err := a.drv.chain.Telemetry(ctx)
	torqueOn := a.drv.torqueOn
	a.drv.mu.Unlock()
	if err != nil {
		return nil, err
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	joints := make([]interface{}, len(tel))
	for i, t := range tel {
		joints[i] = map[string]interface{}{
			"name":          JointNames[i],
			"id":            t.ID,
			"model":         t.Model,
			"raw_position":  t.Raw,
			"degrees":       a.joints[i].ToRadians(t.Raw) * 180 / math.Pi,
			"temperature_c": t.Temperature,
			"voltage_v":     t.Voltage,
			"load_permille": t.Load,
		}
		if t.Flags != "" {
			joints[i].(map[string]interface{})["status_flags"] = t.Flags
		}
	}
	return map[string]interface{}{
		"joints":      joints,
		"torque_on":   torqueOn,
		"manual_mode": a.manualMode,
		"is_moving":   a.moving.Load(),
	}, nil
}

// DoCommand supports:
//
//	{"command": "status"}    servo telemetry, the same as Status
//	{"command": "set_zero"}  calibrate: with torque off and the arm held in the kinematic zero pose,
//	                         rewrite each servo's position offset so that pose reads 2048.
//	{"command": "torque", "enabled": false}
func (a *soArm102) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	name, _ := cmd["command"].(string)
	switch name {
	case "status":
		return a.Status(ctx)
	case "set_zero":
		a.drv.mu.Lock()
		// The servos keep torque across a module restart, so ask them rather than trusting torqueOn.
		torqueOn, err := a.drv.chain.TorqueEnabled(ctx)
		if err != nil || torqueOn {
			a.drv.mu.Unlock()
			if err != nil {
				return nil, err
			}
			// Writing the offsets turns torque off, which would drop an arm the servos are holding.
			return nil, errors.New(`set_zero needs torque off: run {"command": "torque", "enabled": false} ` +
				`or enter manual mode, hold the arm in the zero pose, then run set_zero`)
		}
		err = a.drv.chain.SetZeroHere(ctx)
		a.drv.torqueOn = false
		a.drv.mu.Unlock()
		if err != nil {
			return nil, err
		}
		a.mu.Lock()
		for i := range a.joints {
			a.joints[i].Zero = calib.Center
		}
		a.mu.Unlock()
		return map[string]interface{}{
			"result": "position offsets written; remove zero_positions from the config if set",
		}, nil
	case "torque":
		enabled, ok := cmd["enabled"].(bool)
		if !ok {
			return nil, errors.New(`torque needs "enabled": true or false`)
		}
		if !enabled {
			a.opMgr.CancelRunning(ctx)
		}
		if err := a.drv.setTorque(ctx, enabled); err != nil {
			return nil, err
		}
		return map[string]interface{}{"torque_on": enabled}, nil
	default:
		return nil, fmt.Errorf("unknown command %q; supported: status, set_zero, torque", name)
	}
}

func (a *soArm102) Close(ctx context.Context) error {
	a.mu.Lock()
	a.stopManualTimerLocked()
	a.mu.Unlock()
	a.opMgr.CancelRunning(ctx)
	return a.drv.chain.Close()
}
