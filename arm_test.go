package soarm102

import (
	"context"
	"math"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"

	"soarm102/internal/calib"
)

// fakeChain moves each joint toward its goal at the commanded speed while torque is on.
type fakeChain struct {
	mu     sync.Mutex
	pos    []float64
	goals  []int
	speeds []int
	torque bool
	last   time.Time
	zeroed bool
	limits []int
	acc    int
	// stopAt, when set, is a raw position per servo the fake cannot pass, like an object in the jaws.
	stopAt []int
}

func newFakeChain(raw ...int) *fakeChain {
	c := &fakeChain{last: time.Now()}
	for _, r := range raw {
		c.pos = append(c.pos, float64(r))
		c.goals = append(c.goals, r)
		c.speeds = append(c.speeds, 1)
	}
	return c
}

func (c *fakeChain) advance() {
	now := time.Now()
	dt := now.Sub(c.last).Seconds()
	c.last = now
	if !c.torque {
		return
	}
	for i := range c.pos {
		step := float64(c.speeds[i]) * dt
		d := float64(c.goals[i]) - c.pos[i]
		prev := c.pos[i]
		if math.Abs(d) <= step {
			c.pos[i] = float64(c.goals[i])
		} else {
			c.pos[i] += math.Copysign(step, d)
		}
		// An obstacle at stopAt stops the servo when it would cross it.
		if c.stopAt != nil {
			s := float64(c.stopAt[i])
			if (prev-s)*(c.pos[i]-s) < 0 || (prev == s && c.pos[i] < s) {
				c.pos[i] = s
			}
		}
	}
}

func (c *fakeChain) Positions(context.Context) ([]int, error) {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.advance()
	out := make([]int, len(c.pos))
	for i, p := range c.pos {
		out[i] = int(math.Round(p))
	}
	return out, nil
}

func (c *fakeChain) SetGoals(_ context.Context, goals, speeds []int) error {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.advance()
	copy(c.goals, goals)
	copy(c.speeds, speeds)
	return nil
}

func (c *fakeChain) SetTorque(_ context.Context, on bool) error {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.advance()
	c.torque = on
	return nil
}

func (c *fakeChain) SetAcceleration(units int) {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.acc = units
}

func (c *fakeChain) TorqueEnabled(context.Context) (bool, error) {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.torque, nil
}

func (c *fakeChain) SetTorqueLimit(_ context.Context, permille []int) error {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.limits = append([]int(nil), permille...)
	return nil
}

func (c *fakeChain) Telemetry(ctx context.Context) ([]JointTelemetry, error) {
	pos, _ := c.Positions(ctx)
	out := make([]JointTelemetry, len(pos))
	for i, p := range pos {
		out[i] = JointTelemetry{ID: i + 1, Model: "sts3215", Raw: p, Temperature: 30, Voltage: 12}
	}
	return out, nil
}

func (c *fakeChain) SetZeroHere(context.Context) error {
	c.mu.Lock()
	defer c.mu.Unlock()
	for i := range c.pos {
		c.pos[i] = calib.Center
	}
	c.torque, c.zeroed = false, true
	return nil
}

func (c *fakeChain) Close() error { return nil }

func newTestArm(t *testing.T, conf Config, chain *fakeChain) *soArm102 {
	t.Helper()
	a, err := newArmWithChain(arm.Named("arm"), conf, chain, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	return a
}

func TestKinematicsLoads(t *testing.T) {
	m, err := armModel()
	if err != nil {
		t.Fatal(err)
	}
	if got := len(m.DoF()); got != numJoints {
		t.Fatalf("DoF %d", got)
	}
	// At the zero pose the flange's +Z (tool approach) points along the arm's +X.
	pose, err := m.Transform(make([]referenceframe.Input, numJoints))
	if err != nil {
		t.Fatal(err)
	}
	ov := pose.Orientation().OrientationVectorDegrees()
	if math.Abs(ov.OX-1) > 1e-3 {
		t.Errorf("flange approach axis at zero pose is %+v, want +X", ov)
	}
	t.Logf("flange at zero pose: %v mm, %+v", pose.Point(), ov)
}

func TestMoveToJointPositions(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake", SpeedDegsPerSec: 360}, chain)
	ctx := context.Background()

	target := []referenceframe.Input{0.3, -0.5, 0.8, -0.2, 1.0}
	if err := a.MoveToJointPositions(ctx, target, nil); err != nil {
		t.Fatal(err)
	}
	got, err := a.JointPositions(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	for i := range target {
		if math.Abs(got[i]-target[i]) > calib.CountsToRadians(reachedTolerance) {
			t.Errorf("joint %d at %v, want %v", i, got[i], target[i])
		}
	}
	if moving, _ := a.IsMoving(ctx); moving {
		t.Error("still moving after the move returned")
	}
}

func TestMoveRejectsOutOfLimits(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake"}, chain)
	err := a.MoveToJointPositions(context.Background(), []referenceframe.Input{0, 2.0, 0, 0, 0}, nil)
	if err == nil {
		t.Fatal("expected a limit error for shoulder_lift at 2.0 rad")
	}
	if chain.torque {
		t.Error("torque turned on for a rejected move")
	}
}

func TestDirectionsAndZero(t *testing.T) {
	chain := newFakeChain(2148, 1948, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake", JointDirections: []int{1, -1, 1, 1, 1}}, chain)
	got, err := a.JointPositions(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	want := calib.CountsToRadians(100)
	if math.Abs(got[0]-want) > 1e-9 || math.Abs(got[1]-want) > 1e-9 {
		t.Fatalf("got %v, want joints 0 and 1 at %v", got, want)
	}
}

func TestCancelStopsInPlace(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake", SpeedDegsPerSec: 30}, chain)
	ctx, cancel := context.WithTimeout(context.Background(), 150*time.Millisecond)
	defer cancel()
	err := a.MoveToJointPositions(ctx, []referenceframe.Input{1.5, 0, 0, 0, 0}, nil)
	if err == nil {
		t.Fatal("expected the move to be cancelled")
	}
	chain.mu.Lock()
	defer chain.mu.Unlock()
	if math.Abs(float64(chain.goals[0])-chain.pos[0]) > 5 {
		t.Errorf("goal %d not reset to position %.0f after cancel", chain.goals[0], chain.pos[0])
	}
}

func TestStreamedTrajectory(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake", SpeedDegsPerSec: 360}, chain)
	batches := make(chan []arm.TrajectoryPoint, 2)
	responses := make(chan arm.Response, 2)
	batches <- []arm.TrajectoryPoint{
		{Time: 0, Positions: []referenceframe.Input{0, 0, 0, 0, 0}},
		{Time: 100 * time.Millisecond, Positions: []referenceframe.Input{0.1, 0, 0, 0, 0}},
	}
	batches <- []arm.TrajectoryPoint{{Time: 200 * time.Millisecond, Positions: []referenceframe.Input{0.2, 0, 0, 0, 0}}}
	close(batches)
	if err := a.MoveThroughJointPositionsStreamed(context.Background(), batches, responses, nil); err != nil {
		t.Fatal(err)
	}
	if len(responses) != 2 {
		t.Errorf("got %d responses, want one per batch", len(responses))
	}
	got, _ := a.JointPositions(context.Background(), nil)
	if math.Abs(got[0]-0.2) > calib.CountsToRadians(reachedTolerance) {
		t.Errorf("ended at %v", got[0])
	}
}

func TestManualModeBlocksMoves(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake"}, chain)
	ctx := context.Background()
	if err := a.SetManualMode(ctx, true, 0, nil); err != nil {
		t.Fatal(err)
	}
	if err := a.MoveToJointPositions(ctx, make([]referenceframe.Input, numJoints), nil); err == nil {
		t.Fatal("move allowed in manual mode")
	}
	if err := a.SetManualMode(ctx, false, 0, nil); err != nil {
		t.Fatal(err)
	}
	if !chain.torque {
		t.Error("torque off after leaving manual mode")
	}
}

func TestSetZero(t *testing.T) {
	chain := newFakeChain(100, 200, 300, 400, 500)
	a := newTestArm(t, Config{Port: "fake", ZeroPositions: []int{100, 200, 300, 400, 500}}, chain)
	ctx := context.Background()
	// Under torque, set_zero would drop the arm: it must refuse and leave the servos alone.
	if err := a.drv.setTorque(ctx, true); err != nil {
		t.Fatal(err)
	}
	if _, err := a.DoCommand(ctx, map[string]interface{}{"command": "set_zero"}); err == nil {
		t.Fatal("set_zero allowed with torque on")
	}
	if chain.zeroed || !chain.torque {
		t.Fatal("set_zero touched the servos while refusing")
	}
	if _, err := a.DoCommand(ctx, map[string]interface{}{"command": "torque", "enabled": false}); err != nil {
		t.Fatal(err)
	}
	if _, err := a.DoCommand(ctx, map[string]interface{}{"command": "set_zero"}); err != nil {
		t.Fatal(err)
	}
	got, _ := a.JointPositions(context.Background(), nil)
	for i, g := range got {
		if g != 0 {
			t.Errorf("joint %d reads %v after set_zero", i, g)
		}
	}
}

func TestMoveToPositionPlans(t *testing.T) {
	if testing.Short() {
		t.Skip("motion planning is slow")
	}
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake", SpeedDegsPerSec: 400}, chain)
	ctx := context.Background()
	// A reachable pose: forward kinematics of a known joint configuration.
	want, err := a.model.Transform([]referenceframe.Input{0.4, -0.6, 0.9, 0.3, 0})
	if err != nil {
		t.Fatal(err)
	}
	if err := a.MoveToPosition(ctx, want, nil); err != nil {
		t.Fatal(err)
	}
	got, err := a.EndPosition(ctx, nil)
	if err != nil {
		t.Fatal(err)
	}
	if d := spatialmath.PoseDelta(want, got).Point().Norm(); d > 3 {
		t.Errorf("ended %.1f mm from the target", d)
	}
}

func TestStopEndsStreamedTrajectory(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake", SpeedDegsPerSec: 360}, chain)
	// One batch, then the client goes quiet without closing the stream.
	batches := make(chan []arm.TrajectoryPoint, 1)
	responses := make(chan arm.Response, 1)
	batches <- []arm.TrajectoryPoint{{Time: 0, Positions: []referenceframe.Input{0.05, 0, 0, 0, 0}}}
	errc := make(chan error, 1)
	go func() {
		errc <- a.MoveThroughJointPositionsStreamed(context.Background(), batches, responses, nil)
	}()
	select {
	case <-responses:
	case <-time.After(5 * time.Second):
		t.Fatal("first batch not acknowledged")
	}
	if err := a.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	select {
	case err := <-errc:
		if err == nil {
			t.Error("streamed move returned no error after Stop")
		}
	case <-time.After(2 * time.Second):
		t.Fatal("streamed move still waiting for batches after Stop")
	}
}

func TestTimedManualModeEnds(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake"}, chain)
	ctx := context.Background()
	if err := a.SetManualMode(ctx, true, 50*time.Millisecond, nil); err != nil {
		t.Fatal(err)
	}
	time.Sleep(200 * time.Millisecond)
	if on, _ := a.ManualMode(ctx, nil); on {
		t.Fatal("timed manual mode did not end")
	}
}

func TestManualModeTimerCancelled(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	a := newTestArm(t, Config{Port: "fake"}, chain)
	ctx := context.Background()
	// A short timed manual mode, replaced by an open-ended one: the old timer must not end it.
	if err := a.SetManualMode(ctx, true, 50*time.Millisecond, nil); err != nil {
		t.Fatal(err)
	}
	if err := a.SetManualMode(ctx, true, 0, nil); err != nil {
		t.Fatal(err)
	}
	time.Sleep(200 * time.Millisecond)
	if on, _ := a.ManualMode(ctx, nil); !on {
		t.Fatal("an earlier manual-mode timer ended the current manual mode")
	}
	// Closing the arm stops a pending timer.
	if err := a.SetManualMode(ctx, true, 50*time.Millisecond, nil); err != nil {
		t.Fatal(err)
	}
	if err := a.Close(ctx); err != nil {
		t.Fatal(err)
	}
	time.Sleep(200 * time.Millisecond)
	if chain.torque {
		t.Fatal("manual-mode timer turned torque on after Close")
	}
}

func TestAccelerationSet(t *testing.T) {
	chain := newFakeChain(2048, 2048, 2048, 2048, 2048)
	newTestArm(t, Config{Port: "fake"}, chain)
	if want := accelUnits(0, defaultAccelDegS2); chain.acc != want || want == 0 {
		t.Fatalf("acceleration %d, want %d", chain.acc, want)
	}
	if err := (&Config{Port: "p", AccelDegsPerSec2: 1e6}).validateErr(); err == nil {
		t.Error("absurd acceleration accepted")
	}
}

func (cfg *Config) validateErr() error {
	_, _, err := cfg.Validate("arm")
	return err
}
