package soarm102

import (
	"context"
	"errors"
	"time"

	commonpb "go.viam.com/api/common/v1"
	arm "go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var (
	Arm              = resource.NewModel("robonine", "so-arm102", "arm")
	errUnimplemented = errors.New("unimplemented")
)

func init() {
	resource.RegisterComponent(arm.API, Arm,
		resource.Registration[arm.Arm, Config]{
			Constructor: newSoArm102Arm,
		},
	)
}

type Config struct {
	/*
		Put config attributes here. There should be public/exported fields
		with a `json` parameter at the end of each attribute.

		Example config struct:
			type Config struct {
				Pin   string `json:"pin"`
				Board string `json:"board"`
				MinDeg *float64 `json:"min_angle_deg,omitempty"`
			}

		If your model does not need a config, replace Config in the init
		function with resource.NoNativeConfig
	*/
}

// Validate ensures all parts of the config are valid and important fields exist.
// Returns three values:
//  1. Required dependencies: other resources that must exist for this resource to work.
//  2. Optional dependencies: other resources that may exist but are not required.
//  3. An error if any Config fields are missing or invalid.
//
// The `path` parameter indicates
// where this resource appears in the machine's JSON configuration
// (for example, "components.0"). You can use it in error messages
// to indicate which resource has a problem.
//
// Note: Validate receives a copy of the config; mutations to it will do
// nothing. Fill in any default values in your resource's constructor function
// instead.
func (cfg Config) Validate(path string) ([]string, []string, error) {
	// Add config validation code here
	return nil, nil, nil
}

type soArm102Arm struct {
	resource.AlwaysRebuild
	resource.Named

	name resource.Name

	logger logging.Logger
	cfg    Config

	cancelCtx  context.Context
	cancelFunc func()
}

func newSoArm102Arm(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (arm.Arm, error) {
	conf, err := resource.NativeConfig[Config](rawConf)
	if err != nil {
		return nil, err
	}

	return NewArm(ctx, deps, rawConf.ResourceName(), conf, logger)

}

func NewArm(ctx context.Context, deps resource.Dependencies, name resource.Name, conf Config, logger logging.Logger) (arm.Arm, error) {

	cancelCtx, cancelFunc := context.WithCancel(context.Background())

	s := &soArm102Arm{
		name:       name,
		logger:     logger,
		cfg:        conf,
		cancelCtx:  cancelCtx,
		cancelFunc: cancelFunc,
	}
	return s, nil
}

func (s *soArm102Arm) Name() resource.Name {
	return s.name
}

// EndPosition returns the current position of the arm.
func (s *soArm102Arm) EndPosition(ctx context.Context, extra map[string]interface{}) (spatialmath.Pose, error) {
	var poseRetVal spatialmath.Pose

	return poseRetVal, errUnimplemented
}

// MoveToPosition moves the arm to the given absolute position.
// This will block until done or a new operation cancels this one.
func (s *soArm102Arm) MoveToPosition(ctx context.Context, pose spatialmath.Pose, extra map[string]interface{}) error {
	return errUnimplemented
}

// MoveToJointPositions moves the arm's joints to the given positions.
// This will block until done or a new operation cancels this one.
func (s *soArm102Arm) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, extra map[string]interface{}) error {
	return errUnimplemented
}

// MoveThroughJointPositions moves the arm's joints through the given positions in the order they are specified.
// This will block until done or a new operation cancels this one.
func (s *soArm102Arm) MoveThroughJointPositions(ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, extra map[string]interface{}) error {
	return errUnimplemented
}

// MoveThroughJointPositionsStreamed receives a stream of trajectory point batches and executes
// them in order.
//
// The framework feeds one slice per wire TrajectoryBatch into `batches` and closes it when the
// client ends the stream. The implementation writes a Response to `responses` for each
// acknowledgment it wants to send back, and the framework forwards each onto the wire. Return
// nil once the trajectory is done, or an error on a fault, which the framework turns into the
// terminal gRPC status the client sees.
//
// The obvious nested loop is the intended shape:
// for batch := range batches { for _, p := range batch { ... } }
//
// The framework, not the implementation, owns both channels: it writes and closes `batches`, and
// it closes `responses` after the implementation returns. So an implementation only reads
// `batches` and only writes `responses`, and must not close either. That runs against Go's usual
// sender-closes habit, but it is what keeps a driver trivially correct: write responses, return
// when done.
func (s *soArm102Arm) MoveThroughJointPositionsStreamed(ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, extra map[string]interface{}) error {
	return errUnimplemented
}

// JointPositions returns the current joint positions of the arm.
func (s *soArm102Arm) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	return nil, errUnimplemented
}

func (s *soArm102Arm) Stop(ctx context.Context, extra map[string]interface{}) error {
	return errUnimplemented
}

func (s *soArm102Arm) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	var modelRetVal referenceframe.Model

	return modelRetVal, errUnimplemented
}

func (s *soArm102Arm) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return nil, errUnimplemented
}

func (s *soArm102Arm) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return errUnimplemented
}

func (s *soArm102Arm) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return nil, errUnimplemented
}

func (s *soArm102Arm) Status(ctx context.Context) (map[string]interface{}, error) {
	return nil, errUnimplemented
}

func (s *soArm102Arm) IsMoving(ctx context.Context) (bool, error) {
	return false, errUnimplemented
}

func (s *soArm102Arm) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, errUnimplemented
}

// Get3DModels returns the 3D models of the arm.
func (s *soArm102Arm) Get3DModels(ctx context.Context, extra map[string]interface{}) (map[string]*commonpb.Mesh, error) {
	return nil, errUnimplemented
}

// Properties returns which optional features the arm supports.
func (s *soArm102Arm) Properties(ctx context.Context, extra map[string]interface{}) (arm.Properties, error) {
	var propertiesRetVal arm.Properties

	return propertiesRetVal, errUnimplemented
}

// SetManualMode enables or disables manual mode on the arm.
// enabledFor bounds how long manual mode stays enabled, with one-second resolution; zero means no limit.
func (s *soArm102Arm) SetManualMode(ctx context.Context, manualMode bool, enabledFor time.Duration, extra map[string]interface{}) error {
	return errUnimplemented
}

// ManualMode reports whether the arm is currently in manual mode.
func (s *soArm102Arm) ManualMode(ctx context.Context, extra map[string]interface{}) (bool, error) {
	return false, errUnimplemented
}

func (s *soArm102Arm) Close(context.Context) error {
	// Put close code here
	s.cancelFunc()
	return nil
}
