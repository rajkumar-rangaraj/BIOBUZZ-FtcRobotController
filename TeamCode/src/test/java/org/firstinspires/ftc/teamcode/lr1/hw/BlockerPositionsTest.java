package org.firstinspires.ftc.teamcode.lr1.hw;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * 10 Dec: the v12.1 drop gate LOCKs at servo 75 deg (65 until the 10 Dec evening) and UNLOCKs at servo 0 deg in EVERY OpMode (measured with "LR1
 * Gate Angle Test (web)"; BLOCK > RETRACT now). Servo.setPosition outside 0..1 throws.
 */
public class BlockerPositionsTest {
    private static final File LR1_SRC = new File("src/main/java/org/firstinspires/ftc/teamcode/lr1");
    private static final Pattern WRITE = Pattern.compile("blocker\\.setPosition\\(|servoTo\\(\\s*hw\\.blocker\\s*,");

    @Test
    public void lockIs75DegAndUnlockIs0DegInsideTheServoRange() {
        assertFalse(LR1Config.BLOCKER_V17);
        assertEquals(75.0 / 300.0, LR1Config.BLOCKER_BLOCK_POS, 1e-12);
        assertEquals(0.0, LR1Config.BLOCKER_RETRACT_POS, 0);
        for (boolean retract : new boolean[]{false, true}) {
            double p = LR1Config.blockerPos(retract);
            assertTrue(p >= 0 && p <= 1);
        }
        assertEquals(LR1Config.BLOCKER_BLOCK_POS, LR1Config.blockerPos(false), 0);
        assertEquals(LR1Config.BLOCKER_RETRACT_POS, LR1Config.blockerPos(true), 0);
    }

    @Test
    public void theGateWebTestStartsAtTheLock() {
        assertEquals(75.0, org.firstinspires.ftc.teamcode.lr1.bench.LR1BenchGateAngleWeb.START_SERVO_DEG, 0);
        assertEquals(75.0, org.firstinspires.ftc.teamcode.lr1.bench.LR1BenchGateAngleWeb.TARGET_SERVO_DEG, 0);
    }

    /** every blocker write in every LR1 OpMode uses the common BLOCK / RETRACT (or a bench's own tuned value) */
    @Test
    public void noOpModeWritesItsOwnBlockerNumber() throws IOException {
        assertTrue("run from the TeamCode module: " + LR1_SRC.getAbsolutePath(), LR1_SRC.isDirectory());
        List<File> files = new ArrayList<>();
        collect(LR1_SRC, files);
        int writes = 0;
        List<String> bad = new ArrayList<>();
        for (File f : files) {
            String src = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
            assertFalse(f.getName() + ": the MANUAL special case is gone", src.contains("MANUAL_BLOCKER")
                    || src.contains("manualBlockerPos"));
            Matcher m = WRITE.matcher(src);
            while (m.find()) {
                String arg = argument(src, m.end());
                writes++;
                if (arg.matches("(?s).*\\b\\d+\\.\\d+.*") || arg.matches("(?s)\\s*\\d.*")) {
                    bad.add(f.getName() + ": " + arg.trim());
                }
            }
        }
        assertTrue("found the blocker writes", writes >= 20);
        assertTrue("literal blocker positions: " + bad, bad.isEmpty());
    }

    private static void collect(File dir, List<File> out) {
        File[] list = dir.listFiles();
        if (list == null) {
            return;
        }
        for (File f : list) {
            if (f.isDirectory()) {
                collect(f, out);
            } else if (f.getName().endsWith(".java")) {
                out.add(f);
            }
        }
    }

    /** the text up to the matching ')' */
    private static String argument(String src, int from) {
        int depth = 1;
        for (int i = from; i < src.length(); i++) {
            char c = src.charAt(i);
            if (c == '(') {
                depth++;
            } else if (c == ')' && --depth == 0) {
                return src.substring(from, i);
            }
        }
        return src.substring(from);
    }
}
