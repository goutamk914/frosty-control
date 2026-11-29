package org.firstinspires.ftc.teamcode.frosty.collection;

import org.firstinspires.ftc.teamcode.frosty.core.Angles;
import org.firstinspires.ftc.teamcode.frosty.core.MonoClock;
import org.firstinspires.ftc.teamcode.frosty.core.Pose2d;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Picks which tracked ball to go for. The score is an ESTIMATED COST IN SECONDS (lower is
 * better). It is a readable heuristic, not an optimal policy:
 * <pre>
 *   cost = travel_s                       distance to approach pose / speedEst
 *                                         + |turn to face it| / turnEst
 *        + wAge     * seconds since last seen
 *        + wQuality * (1 - mean detector score)
 *        + wFail    * failed attempts at this ball
 * </pre>
 * Infeasible balls (outside the corridor, illegal approach pose, path leaves the corridor),
 * unconfirmed tracks and abandoned tracks are excluded, with the reason kept.
 * <p>
 * RETAIN / REPLACE / ABANDON: the current target is kept unless it disappeared, became
 * infeasible/abandoned, or another ball is cheaper by more than {@code switchMargin} seconds.
 * Small score changes therefore never cause target flip-flopping.
 */
public final class TargetSelector {

    /** Cost breakdown for one ball (logged; used for the portfolio explanation). */
    public static final class Candidate {
        public final int trackId;
        public final double cost, travelS, agePen, qualityPen, failPen;
        public final String excluded;   // null when eligible

        Candidate(int id, double travelS, double agePen, double qualityPen, double failPen, String excluded) {
            this.trackId = id;
            this.travelS = travelS;
            this.agePen = agePen;
            this.qualityPen = qualityPen;
            this.failPen = failPen;
            this.cost = travelS + agePen + qualityPen + failPen;
            this.excluded = excluded;
        }
    }

    public static final class Selection {
        public final int trackId;          // -1 when nothing eligible
        public final String decision;      // initial | retained | replaced | none | current_lost
        public final Candidate chosen;
        public final List<Candidate> considered;

        Selection(int id, String decision, Candidate chosen, List<Candidate> considered) {
            this.trackId = id;
            this.decision = decision;
            this.chosen = chosen;
            this.considered = Collections.unmodifiableList(considered);
        }
    }

    private final double speedEst, turnEstDegPerS, wAge, wQuality, wFail, switchMargin;
    private final CollectionGeometry geom;

    public TargetSelector(double speedEstInPerS, double turnEstDegPerS, double wAge, double wQuality,
                          double wFail, double switchMarginS, CollectionGeometry geom) {
        this.speedEst = speedEstInPerS;
        this.turnEstDegPerS = turnEstDegPerS;
        this.wAge = wAge;
        this.wQuality = wQuality;
        this.wFail = wFail;
        this.switchMargin = switchMarginS;
        this.geom = geom;
    }

    public Candidate evaluate(Pose2d robot, BallTracker tracker, BallTracker.Track t, long now) {
        String excluded = null;
        if (t.abandoned()) excluded = "abandoned";
        else if (!tracker.confirmed(t)) excluded = "unconfirmed";
        else excluded = geom.infeasibility(robot, t.x(), t.y());
        Pose2d ap = geom.approachPose(robot, t.x(), t.y());
        double turnDeg = Math.abs(Math.toDegrees(Angles.diff(ap.heading, robot.heading)));
        double travel = robot.distanceTo(ap) / speedEst + turnDeg / turnEstDegPerS;
        double age = Math.max(0, (now - t.lastSeen()) / (double) MonoClock.NANOS_PER_S);
        return new Candidate(t.id, travel, wAge * age, wQuality * (1 - t.meanDetectorScore()),
                wFail * t.fails(), excluded);
    }

    public Selection select(Pose2d robot, BallTracker tracker, int currentId, long now) {
        List<Candidate> all = new ArrayList<>();
        Candidate best = null, current = null;
        for (BallTracker.Track t : tracker.tracks()) {
            Candidate c = evaluate(robot, tracker, t, now);
            all.add(c);
            if (c.excluded != null) continue;
            if (best == null || c.cost < best.cost) best = c;
            if (t.id == currentId) current = c;
        }
        if (current != null) {
            if (best != null && best.trackId != currentId && best.cost < current.cost - switchMargin)
                return new Selection(best.trackId, "replaced", best, all);
            return new Selection(currentId, "retained", current, all);
        }
        if (best == null) return new Selection(-1, currentId >= 0 ? "current_lost" : "none", null, all);
        return new Selection(best.trackId, currentId >= 0 ? "current_lost" : "initial", best, all);
    }
}
