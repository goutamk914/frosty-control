package org.firstinspires.ftc.teamcode.frosty;

import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.frosty.core.FrostyConfig;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationManager;
import org.firstinspires.ftc.teamcode.frosty.localization.LocalizationReplay;
import org.junit.Test;

import java.io.File;
import java.nio.charset.Charset;
import java.nio.file.Files;
import java.util.List;

/**
 * Command-line replay of a REAL robot log through the Project 3 estimator, run via Gradle so
 * it uses exactly the robot's Java code (no second implementation in Python to drift).
 * Skipped unless FROSTY_REPLAY_IN is set.
 * <pre>
 *   FROSTY_REPLAY_IN=logs/raw/R....jsonl FROSTY_REPLAY_OUT=tools/frosty/out/replay.jsonl \
 *   FROSTY_REPLAY_MODE=CORRECT FROSTY_REPLAY_GAIN_XY=0.3 \
 *   ./gradlew --no-daemon :TeamCode:testDebugUnitTest --tests '*ReplayCli*'
 * </pre>
 * --no-daemon makes sure the environment variables reach the test JVM. Gains/limits default
 * to FrostyConfig; FROSTY_REPLAY_GAIN_XY overrides the position gain for gain sweeps.
 */
public class ReplayCli {

    @Test
    public void replay() throws Exception {
        String in = System.getenv("FROSTY_REPLAY_IN");
        assumeTrue("FROSTY_REPLAY_IN not set; nothing to replay", in != null && !in.isEmpty());
        String out = System.getenv("FROSTY_REPLAY_OUT");
        if (out == null || out.isEmpty()) out = in.replace(".jsonl", "") + "_REPLAY.jsonl";
        String modeName = System.getenv("FROSTY_REPLAY_MODE");
        LocalizationManager.Mode mode = modeName == null ? LocalizationManager.Mode.CORRECT
                : LocalizationManager.Mode.valueOf(modeName);
        String g = System.getenv("FROSTY_REPLAY_GAIN_XY");
        double gainXY = g == null ? FrostyConfig.Loc.GAIN_XY.value : Double.parseDouble(g);

        List<String> lines = Files.readAllLines(new File(in).toPath(), Charset.forName("UTF-8"));
        List<String> result = LocalizationReplay.run(lines, mode,
                new LocalizationManager.Gains(gainXY, FrostyConfig.Loc.GAIN_HEADING.value,
                        FrostyConfig.Loc.RELOC_STILL.value),
                FrostyConfig.Loc.gateLimits(), (int) FrostyConfig.Loc.HISTORY_SAMPLES.value);
        File outFile = new File(out);
        if (outFile.exists()) throw new IllegalStateException("refusing to overwrite " + outFile);
        File parent = outFile.getAbsoluteFile().getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs())
            throw new IllegalStateException("cannot create " + parent);
        Files.write(outFile.toPath(), result, Charset.forName("UTF-8"));
        System.out.println("replayed " + lines.size() + " records -> " + result.size() + " records in " + outFile);
    }
}
