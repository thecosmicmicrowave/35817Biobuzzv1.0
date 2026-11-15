package org.firstinspires.ftc.teamcode.vision;

/** Test and sim stand-in for the camera: the state is whatever the test sets. */
public class FakeHiveWatcher implements HiveWatcher {
    public HiveState state = HiveState.A_UP;
    public int updates = 0;
    public int closes = 0;

    @Override
    public HiveState state() {
        return state;
    }

    @Override
    public void update() {
        updates++;
    }

    @Override
    public void close() {
        closes++;
    }

    @Override
    public String problem() {
        return "";
    }
}
