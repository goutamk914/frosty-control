package org.firstinspires.ftc.teamcode.frosty.core;

import java.util.EnumMap;
import java.util.Map;

/**
 * Single-owner rule for every actuator group: only one component may command an actuator at a
 * time. A component must {@link #claim} before commanding and {@link #release} when done.
 * Hardware wrappers ({@code hw.FrostyHardware}) check {@link #isOwner} and ignore commands
 * from a non-owner, so a bug that "forgets" to claim cannot fight another controller.
 * <p>
 * The driver's TeleOp code is just another owner ({@link #DRIVER}). Assists take an actuator
 * from the driver only through an explicit hand-over in the OpMode, and give it back on
 * release, cancel, fault or stop.
 */
public final class ActuatorArbiter {

    /** Actuator groups. Drive is split so an assist can own rotation while the driver keeps translation. */
    public enum Actuator { DRIVE_TRANSLATION, DRIVE_ROTATION, FLYWHEEL, STOPPER, INTAKE }

    public static final String DRIVER = "driver";

    /** Notified on every ownership change (for the event log). */
    public interface Listener {
        void onChange(Actuator actuator, String from, String to);
    }

    private final Map<Actuator, String> owners = new EnumMap<>(Actuator.class);
    private final Listener listener;

    public ActuatorArbiter(Listener listener) {
        this.listener = listener;
    }

    /** Take ownership if free or already ours. Returns false (and changes nothing) otherwise. */
    public boolean claim(Actuator a, String who) {
        String cur = owners.get(a);
        if (cur != null && !cur.equals(who)) return false;
        if (cur == null) {
            owners.put(a, who);
            if (listener != null) listener.onChange(a, null, who);
        }
        return true;
    }

    /** Claim several at once: all or nothing. */
    public boolean claimAll(String who, Actuator... as) {
        for (Actuator a : as) {
            String cur = owners.get(a);
            if (cur != null && !cur.equals(who)) return false;
        }
        for (Actuator a : as) claim(a, who);
        return true;
    }

    /** Release if we own it; releasing something we don't own is a no-op. */
    public void release(Actuator a, String who) {
        if (who.equals(owners.get(a))) {
            owners.remove(a);
            if (listener != null) listener.onChange(a, who, null);
        }
    }

    public void releaseAll(String who) {
        for (Actuator a : Actuator.values()) release(a, who);
    }

    public boolean isOwner(Actuator a, String who) {
        return who.equals(owners.get(a));
    }

    /** Current owner, or null when free. */
    public String ownerOf(Actuator a) {
        return owners.get(a);
    }
}
