// Command demo drives an SO-ARM 102 through a short show-and-tell sequence with the Viam Go SDK:
// it unfolds from the rest pose, looks around, works the gripper and parks again.
//
// Every pose is checked against the arm's own kinematics before the arm moves: the gripper tip
// must stay above the table and in front of the base. Run with -dry to print the checks only.
//
//	go run ./examples/demo -address <machine>.viam.cloud -key-id <id> -key <key>
package main

import (
	"context"
	"flag"
	"fmt"
	"log"
	"math"
	"os"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/robot/client"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/utils/rpc"
)

// gripperTipMM is the distance from the arm's flange to the jaw tips.
const gripperTipMM = 131.5

type step struct {
	name   string
	joints []float64 // degrees: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll
	grip   string    // "open", "grab" or "" after the move
	pause  time.Duration
}

var rest = []float64{0, 87, -85, 0, 0}

var sequence = []step{
	{name: "unfold", joints: []float64{0, 45, -45, 0, 0}},
	{name: "ready", joints: []float64{0, 0, 0, 0, 0}, grip: "open", pause: time.Second},
	{name: "look up", joints: []float64{0, -10, 35, -40, 0}, pause: 500 * time.Millisecond},
	{name: "reach forward", joints: []float64{0, -20, 10, 20, 0}, pause: 500 * time.Millisecond},
	{name: "grab", joints: []float64{0, -20, 10, 20, 0}, grip: "grab", pause: 500 * time.Millisecond},
	{name: "release", joints: []float64{0, -20, 10, 20, 0}, grip: "open"},
	{name: "turn right", joints: []float64{45, -20, 10, 20, 0}, pause: 500 * time.Millisecond},
	{name: "turn left", joints: []float64{-45, -20, 10, 20, 0}, pause: 500 * time.Millisecond},
	{name: "roll wrist", joints: []float64{0, -10, 20, 20, 90}},
	{name: "roll back", joints: []float64{0, -10, 20, 20, -90}},
	{name: "centre", joints: []float64{0, 0, 0, 0, 0}, pause: time.Second},
	{name: "fold", joints: []float64{0, 45, -45, 0, 0}},
	{name: "park", joints: rest},
}

func main() {
	address := flag.String("address", os.Getenv("VIAM_ADDRESS"), "machine address, e.g. my-arm-main.xxxx.viam.cloud")
	keyID := flag.String("key-id", os.Getenv("VIAM_API_KEY_ID"), "machine API key ID")
	key := flag.String("key", os.Getenv("VIAM_API_KEY"), "machine API key")
	armName := flag.String("arm", "arm", "arm component name")
	gripName := flag.String("gripper", "gripper", "gripper component name")
	speed := flag.Float64("speed", 60, "joint speed, degrees per second")
	minZ := flag.Float64("min-z", 40, "lowest the gripper tip may go, mm above the base plate")
	minX := flag.Float64("min-x", -40, "furthest the gripper tip may go behind the base, mm")
	dry := flag.Bool("dry", false, "check the poses and print them, but do not move")
	flag.Parse()
	if *address == "" || *keyID == "" || *key == "" {
		log.Fatal("need -address, -key-id and -key (or VIAM_ADDRESS, VIAM_API_KEY_ID, VIAM_API_KEY)")
	}

	ctx := context.Background()
	logger := logging.NewLogger("demo")
	machine, err := client.New(ctx, *address, logger, client.WithDialOptions(rpc.WithEntityCredentials(
		*keyID, rpc.Credentials{Type: rpc.CredentialsTypeAPIKey, Payload: *key})))
	if err != nil {
		log.Fatal(err)
	}
	defer func() { _ = machine.Close(ctx) }()
	a, err := arm.FromProvider(machine, *armName)
	if err != nil {
		log.Fatal(err)
	}
	g, err := gripper.FromProvider(machine, *gripName)
	if err != nil {
		log.Fatal(err)
	}
	model, err := a.Kinematics(ctx)
	if err != nil {
		log.Fatal(err)
	}

	// Check every pose before anything moves.
	for _, s := range sequence {
		tip, err := tipPosition(model, s.joints)
		if err != nil {
			log.Fatalf("%s: %v", s.name, err)
		}
		fmt.Printf("%-14s joints %v  tip x %6.0f y %6.0f z %6.0f mm\n", s.name, s.joints, tip.X, tip.Y, tip.Z)
		if tip.Z < *minZ || tip.X < *minX {
			log.Fatalf("%s: the gripper tip would leave the safe zone (z >= %.0f, x >= %.0f mm)", s.name, *minZ, *minX)
		}
	}
	if *dry {
		return
	}

	for _, s := range sequence {
		fmt.Println(s.name)
		if err := a.MoveThroughJointPositions(ctx, [][]referenceframe.Input{radians(s.joints)},
			&arm.MoveOptions{MaxVelRads: *speed * math.Pi / 180}, nil); err != nil {
			log.Fatalf("%s: %v", s.name, err)
		}
		switch s.grip {
		case "open":
			err = g.Open(ctx, nil)
		case "grab":
			_, err = g.Grab(ctx, nil)
		}
		if err != nil {
			log.Fatalf("%s: %v", s.name, err)
		}
		time.Sleep(s.pause)
	}
}

func radians(deg []float64) []referenceframe.Input {
	out := make([]referenceframe.Input, len(deg))
	for i, d := range deg {
		out[i] = d * math.Pi / 180
	}
	return out
}

// tipPosition returns where the gripper's jaw tips would be, in the arm's base frame.
func tipPosition(model referenceframe.Model, deg []float64) (r3.Vector, error) {
	flange, err := model.Transform(radians(deg))
	if err != nil {
		return r3.Vector{}, err
	}
	return spatialmath.Compose(flange, spatialmath.NewPoseFromPoint(r3.Vector{Z: gripperTipMM})).Point(), nil
}
