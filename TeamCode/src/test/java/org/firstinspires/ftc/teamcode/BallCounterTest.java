package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.BallCounter.Direction;
import org.junit.Before;
import org.junit.Test;

public class BallCounterTest {

    private static final double CLEAR = 10.0;
    private static final double BALL = 1.0;
    private static final double NONE = Double.NaN;

    private BallCounter counter;

    @Before
    public void setUp() {
        counter = new BallCounter();
    }

    /** One ball passes the entry sensor. */
    private void entryPass(Direction dir) {
        counter.update(BALL, NONE, dir);
        counter.update(BALL, NONE, dir);
        counter.update(CLEAR, NONE, dir);
    }

    /** One ball passes the exit sensor. */
    private void exitPass() {
        counter.update(NONE, BALL, Direction.STOPPED);
        counter.update(NONE, CLEAR, Direction.STOPPED);
    }

    @Test
    public void countsBallsComingIn() {
        entryPass(Direction.IN);
        entryPass(Direction.IN);
        assertEquals(2, counter.getCount());
    }

    @Test
    public void ballHeldAtSensorCountsOnce() {
        for (int i = 0; i < 50; i++)
            counter.update(BALL, NONE, Direction.IN);
        assertEquals(1, counter.getCount());
    }

    @Test
    public void hysteresisIgnoresJitterAtThreshold() {
        counter.update(BallCounter.TRIGGER_IN - 0.1, NONE, Direction.IN);
        // Wobble between trigger and release thresholds — still the same ball.
        for (int i = 0; i < 10; i++) {
            counter.update(BallCounter.TRIGGER_IN + 0.2, NONE, Direction.IN);
            counter.update(BallCounter.TRIGGER_IN - 0.1, NONE, Direction.IN);
        }
        assertEquals(1, counter.getCount());
    }

    @Test
    public void capsAtMax() {
        for (int i = 0; i < BallCounter.MAX_BALLS + 3; i++)
            entryPass(Direction.IN);
        assertEquals(BallCounter.MAX_BALLS, counter.getCount());
        assertTrue(counter.isFull());
    }

    @Test
    public void ejectThroughEntryDecrements() {
        entryPass(Direction.IN);
        entryPass(Direction.IN);
        entryPass(Direction.OUT);
        assertEquals(1, counter.getCount());
    }

    @Test
    public void stoppedIntakeDoesNotCount() {
        entryPass(Direction.STOPPED);
        assertEquals(0, counter.getCount());
    }

    @Test
    public void exitCountsWhenBallFullyLeaves() {
        counter.setCount(3);
        counter.update(NONE, BALL, Direction.STOPPED);
        assertEquals("still in front of the sensor", 3, counter.getCount());
        counter.update(NONE, CLEAR, Direction.STOPPED);
        assertEquals(2, counter.getCount());
    }

    @Test
    public void neverGoesNegative() {
        exitPass();
        entryPass(Direction.OUT);
        assertEquals(0, counter.getCount());
        assertTrue(counter.isEmpty());
    }

    @Test
    public void setCountClamps() {
        counter.setCount(99);
        assertEquals(BallCounter.MAX_BALLS, counter.getCount());
        counter.setCount(-2);
        assertEquals(0, counter.getCount());
    }
}
