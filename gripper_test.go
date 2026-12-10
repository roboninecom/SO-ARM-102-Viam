package soarm102

import (
	"context"
	"math"
	"testing"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
)

func intp(v int) *int { return &v }

// The fake gripper: closed at 1000 counts, open at 2000 (about 12 counts per mm).
func newTestGripper(t *testing.T, start int) (*soArm102Gripper, *fakeChain) {
	t.Helper()
	chain := newFakeChain(start)
	conf := GripperConfig{Port: "fake", ClosedPosition: intp(1000), OpenPosition: intp(2000), SpeedDegsPerSec: 400}
	return newGripperWithChain(gripper.Named("gripper"), conf, chain, logging.NewTestLogger(t)), chain
}

func TestGripperOpen(t *testing.T) {
	g, chain := newTestGripper(t, 1000)
	if err := g.Open(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	if p, _ := chain.Positions(context.Background()); absInt(p[0]-2000) > reachedTolerance {
		t.Fatalf("open at %d", p[0])
	}
	if chain.limits[0] != 1000 {
		t.Errorf("torque limit %d while opening, want full", chain.limits[0])
	}
}

func TestGripperGrabNothing(t *testing.T) {
	g, chain := newTestGripper(t, 2000)
	got, err := g.Grab(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	if got {
		t.Error("reported holding with empty jaws")
	}
	if chain.limits[0] != defaultGripForcePercent*10 {
		t.Errorf("torque limit %d while grabbing", chain.limits[0])
	}
}

func TestGripperGrabObject(t *testing.T) {
	g, chain := newTestGripper(t, 2000)
	// An object 40 mm wide stops the jaws.
	contact := 1000 + int(math.Round(40*countsPerMM(1000, 2000)))
	chain.stopAt = []int{contact}
	got, err := g.Grab(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	if !got {
		t.Fatal("did not detect the object")
	}
	st, err := g.IsHoldingSomething(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	if !st.IsHoldingSomething {
		t.Error("IsHoldingSomething false after a successful grab")
	}
	if w := st.Meta["width_mm"].(float64); math.Abs(w-40) > 1 {
		t.Errorf("width %v mm, want 40", w)
	}
	// The goal presses past the contact point, toward closed.
	if chain.goals[0] >= contact {
		t.Errorf("holding goal %d not past contact %d", chain.goals[0], contact)
	}
}

func TestGripperUncalibrated(t *testing.T) {
	chain := newFakeChain(1500)
	g := newGripperWithChain(gripper.Named("g"), GripperConfig{Port: "fake"}, chain, logging.NewTestLogger(t))
	ctx := context.Background()
	if err := g.Open(ctx, nil); err == nil {
		t.Fatal("Open worked without calibration")
	}
	if _, err := g.DoCommand(ctx, map[string]interface{}{"command": "calibrate_closed"}); err != nil {
		t.Fatal(err)
	}
	chain.pos[0] = 2500
	res, err := g.DoCommand(ctx, map[string]interface{}{"command": "calibrate_open"})
	if err != nil {
		t.Fatal(err)
	}
	if res["closed_position"] != 1500 || res["open_position"] != 2500 || res["calibrated"] != true {
		t.Fatalf("got %v", res)
	}
	if err := g.Open(ctx, nil); err != nil {
		t.Fatal(err)
	}
}

func TestGripperKinematics(t *testing.T) {
	g, _ := newTestGripper(t, 1000)
	m, err := g.Kinematics(context.Background())
	if err != nil {
		t.Fatal(err)
	}
	if len(m.DoF()) != 0 {
		t.Errorf("gripper has %d DoF, want 0", len(m.DoF()))
	}
	geoms, err := g.Geometries(context.Background(), nil)
	if err != nil || len(geoms) != 1 {
		t.Fatalf("geometries %v, %v", geoms, err)
	}
}

func TestGripperConfigValidate(t *testing.T) {
	bad := []GripperConfig{
		{},
		{Port: "p", ClosedPosition: intp(1000)},
		{Port: "p", ClosedPosition: intp(1000), OpenPosition: intp(1010)},
		{Port: "p", GripForcePercent: 150},
	}
	for i, c := range bad {
		if _, _, err := c.Validate("g"); err == nil {
			t.Errorf("config %d accepted", i)
		}
	}
}

func TestGripperRefusesOutsideTravel(t *testing.T) {
	// Reading far outside 1000..2000 means the calibrated travel runs the wrong way round the wrap.
	g, chain := newTestGripper(t, 3000)
	if err := g.Open(context.Background(), nil); err == nil {
		t.Fatal("opened from outside the calibrated travel")
	}
	if _, err := g.Grab(context.Background(), nil); err == nil {
		t.Fatal("grabbed from outside the calibrated travel")
	}
	if chain.torque {
		t.Error("torque turned on for a refused move")
	}
}

func TestGripperRangeChecks(t *testing.T) {
	for _, c := range []struct{ closed, open int }{{4000, 4096}, {-1, 2000}, {1000, 1020}} {
		conf := GripperConfig{Port: "p", ClosedPosition: intp(c.closed), OpenPosition: intp(c.open)}
		if _, _, err := conf.Validate("g"); err == nil {
			t.Errorf("closed %d open %d accepted", c.closed, c.open)
		}
	}
	// The reference follower: closed 4000, open 105, nearly a full turn without crossing the wrap.
	conf := GripperConfig{Port: "p", ClosedPosition: intp(4000), OpenPosition: intp(105)}
	if _, _, err := conf.Validate("g"); err != nil {
		t.Errorf("reference calibration rejected: %v", err)
	}
	if err := checkInTravel(70, 4000, 105); err != nil {
		t.Errorf("open stop past the recorded end rejected: %v", err)
	}
}
