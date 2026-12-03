// Command findstop drives one joint slowly, at reduced torque, until it meets a mechanical stop,
// and prints the raw position there. The other joints hold where they are. Stop viam-server first:
// the servo bus can only have one user.
package main

import (
	"context"
	"flag"
	"fmt"
	"log"
	"os"
	"os/signal"
	"time"

	"github.com/hipsterbrown/feetech-servo/feetech"

	"soarm102/internal/busmgr"
)

func main() {
	port := flag.String("port", "/dev/ttyACM0", "serial port")
	id := flag.Int("id", 0, "servo ID to drive")
	dir := flag.Int("dir", 0, "+1 to increase raw counts, -1 to decrease")
	limit := flag.Int("torque", 300, "torque limit while probing, per mille")
	step := flag.Int("step", 6, "counts per 40 ms tick")
	maxTravel := flag.Int("max", 1200, "give up after this many counts")
	lag := flag.Int("lag", 70, "goal-to-position lag, in counts, that counts as a stall")
	shift := flag.Int("shift", 0, "instead of probing: turn the servo's torque off and shift its reading by this many counts")
	flag.Parse()
	if *shift != 0 {
		shiftReading(*port, *id, *shift)
		return
	}
	if *id == 0 || (*dir != 1 && *dir != -1) {
		log.Fatal("need -id and -dir 1 or -1")
	}
	ctx, cancel := signal.NotifyContext(context.Background(), os.Interrupt)
	defer cancel()
	bus, release, err := busmgr.Acquire(*port, 1000000)
	if err != nil {
		log.Fatal(err)
	}
	defer func() { _ = release() }()
	var servos []*feetech.Servo
	for i := 1; i <= 6; i++ {
		servos = append(servos, feetech.NewServo(bus, i, &feetech.ModelSTS3215))
	}
	g := feetech.NewServoGroup(bus, servos...)
	pos, err := g.Positions(ctx)
	if err != nil {
		log.Fatal(err)
	}
	// Hold every joint where it is, then cap the probed joint's torque.
	if err := g.SetPositions(ctx, pos); err != nil {
		log.Fatal(err)
	}
	if err := g.EnableAll(ctx); err != nil {
		log.Fatal(err)
	}
	proto := bus.Protocol()
	writeLimit := func(v int) error {
		return bus.SyncWrite(context.Background(), feetech.RegTorqueLimit.Address, int(feetech.RegTorqueLimit.Size),
			map[int][]byte{*id: proto.EncodeWord(uint16(v))})
	}
	if err := writeLimit(*limit); err != nil {
		log.Fatal(err)
	}
	defer func() { _ = writeLimit(1000) }()
	s := servos[*id-1]
	start := pos[*id]
	goal, stalled := start, 0
	fmt.Printf("servo %d start %d\n", *id, start)
	tick := time.NewTicker(40 * time.Millisecond)
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			log.Print("interrupted")
			p, _ := s.Position(context.Background())
			_ = s.SetPosition(context.Background(), p)
			return
		case <-tick.C:
		}
		p, err := s.Position(ctx)
		if err != nil {
			log.Print(err)
			continue
		}
		if *dir*(goal-p) > *lag {
			stalled++
		} else {
			stalled = 0
			if *dir*(goal-start) < *maxTravel {
				goal += *dir * *step
				if err := s.SetPosition(ctx, goal); err != nil {
					log.Print(err)
				}
			}
		}
		if stalled >= 5 || *dir*(p-start) >= *maxTravel-*lag {
			back := p - *dir*15
			if err := s.SetPosition(ctx, back); err != nil {
				log.Print(err)
			}
			why := "stop"
			if stalled < 5 {
				why = "max travel, no stop"
			}
			fmt.Printf("servo %d %s at raw %d (travel %d counts = %.1f°), holding at %d\n",
				*id, why, p, p-start, float64(p-start)*360/4096, back)
			return
		}
	}
}

// shiftReading rewrites the servo's position offset so its present position reads shift counts more.
// The servo reports actual - offset, so the offset drops by shift.
func shiftReading(port string, id, shift int) {
	ctx := context.Background()
	bus, release, err := busmgr.Acquire(port, 1000000)
	if err != nil {
		log.Fatal(err)
	}
	defer func() { _ = release() }()
	s := feetech.NewServo(bus, id, &feetech.ModelSTS3215)
	if err := s.Disable(ctx); err != nil {
		log.Fatal(err)
	}
	before, err := s.Position(ctx)
	if err != nil {
		log.Fatal(err)
	}
	m, err := bus.SyncRead(ctx, feetech.RegPositionOffset.Address, 2, []int{id})
	if err != nil {
		log.Fatal(err)
	}
	proto := bus.Protocol()
	w := int(proto.DecodeWord(m[id]))
	off := w & 0x7FF
	if w&(1<<11) != 0 {
		off = -off
	}
	// Readings wrap at 4096, so offsets that differ by 4096 are the same offset.
	newOff := ((off-shift)%4096+4096+2048)%4096 - 2048
	if newOff < -2047 || newOff > 2047 {
		log.Fatalf("offset %d out of range", newOff)
	}
	enc := uint16(newOff)
	if newOff < 0 {
		enc = uint16(-newOff) | 1<<11
	}
	if err := s.WriteRegister(ctx, "position_offset", proto.EncodeWord(enc)); err != nil {
		log.Fatal(err)
	}
	after, err := s.Position(ctx)
	if err != nil {
		log.Fatal(err)
	}
	fmt.Printf("servo %d offset %d -> %d, reading %d -> %d (torque off)\n", id, off, newOff, before, after)
}
