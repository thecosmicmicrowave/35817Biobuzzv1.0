package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * A floor pickup in one or more stages: each stage is a {@link BallCurve} (an optional turn in place, then one smooth
 * curve). Stage k starts where stage k-1 ended, facing the way it ended. Immutable.
 */
public final class BallPlan {

    /** Nothing to drive. */
    public static final BallPlan EMPTY = new BallPlan(Collections.<BallCurve>emptyList());

    private final List<BallCurve> stages;

    BallPlan(List<BallCurve> stages) {
        this.stages = Collections.unmodifiableList(new ArrayList<>(stages));
    }

    /** One stage. */
    static BallPlan of(BallCurve curve) {
        return curve.isEmpty() ? EMPTY : new BallPlan(Collections.singletonList(curve));
    }

    public boolean isEmpty() {
        return stages.isEmpty();
    }

    public List<BallCurve> stages() {
        return stages;
    }

    public int stageCount() {
        return stages.size();
    }

    /** Every ball the plan takes, stage by stage. */
    public List<FloorBall> covered() {
        List<FloorBall> out = new ArrayList<>();
        for (BallCurve c : stages) {
            out.addAll(c.covered());
        }
        return out;
    }

    /** Every stage's aim points, stage by stage. */
    public List<Pose> aims() {
        List<Pose> out = new ArrayList<>();
        for (BallCurve c : stages) {
            out.addAll(c.aims());
        }
        return out;
    }

    /** Every stage's samples, stage by stage (for drawing one colour; stages() for one colour each). */
    public List<Pose> samples() {
        List<Pose> out = new ArrayList<>();
        for (BallCurve c : stages) {
            out.addAll(c.samples());
        }
        return out;
    }

    /** The sum of the stages' scores (each includes its turn in place). */
    public double cost() {
        double sum = 0;
        for (BallCurve c : stages) {
            sum += c.cost();
        }
        return sum;
    }

    /** Where the last stage ends. */
    public Pose end() {
        return stages.get(stages.size() - 1).end();
    }

    BallPlan rotate180() {
        List<BallCurve> out = new ArrayList<>();
        for (BallCurve c : stages) {
            out.add(c.rotate180());
        }
        return new BallPlan(out);
    }
}
