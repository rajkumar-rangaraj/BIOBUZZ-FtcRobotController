package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.variable.CustomVariable;

/**
 * Reads a value the FTC Dashboard Configuration panel holds for one @Config group (9 Dec: the dashboard's copy of a
 * class is not the one the SDK runs - its static fields never change in the OpMode, so read the config tree).
 * Falls back to the given default when the dashboard or the field is missing.
 */
final class WebCfg {
    private final String group;

    WebCfg(String group) {
        this.group = group;
    }

    Object raw(String name, Object fallback) {
        final Object[] out = {fallback};
        try {
            FtcDashboard.getInstance().withConfigRoot(root -> {
                CustomVariable g = (CustomVariable) root.getVariable(group);
                Object v = g == null || g.getVariable(name) == null ? null : g.getVariable(name).getValue();
                if (v != null) {
                    out[0] = v;
                }
            });
        } catch (RuntimeException e) {
            return fallback;
        }
        return out[0];
    }

    double num(String name, double fallback) {
        Object v = raw(name, fallback);
        return v instanceof Number && Double.isFinite(((Number) v).doubleValue()) ? ((Number) v).doubleValue() : fallback;
    }

    int integer(String name, int fallback) {
        Object v = raw(name, fallback);
        return v instanceof Number ? ((Number) v).intValue() : fallback;
    }

    boolean bool(String name, boolean fallback) {
        Object v = raw(name, fallback);
        return v instanceof Boolean ? (Boolean) v : fallback;
    }

    String str(String name, String fallback) {
        Object v = raw(name, fallback);
        return v == null ? fallback : v.toString();
    }

    /** a dashboard "button": an integer you raise by 1 and save; true once per change */
    static final class Counter {
        private final WebCfg cfg;
        private final String name;
        private int last;

        Counter(WebCfg cfg, String name, int start) {
            this.cfg = cfg;
            this.name = name;
            this.last = cfg.integer(name, start);
        }

        boolean changed() {
            int v = cfg.integer(name, last);
            if (v != last) {
                last = v;
                return true;
            }
            return false;
        }
    }
}
