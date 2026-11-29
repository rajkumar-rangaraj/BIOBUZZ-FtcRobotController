package org.firstinspires.ftc.teamcode.lr1.logic;

import java.util.Locale;

/** Result of one component check: a verdict plus a one-line reason a student can act on. Pure Java. */
public final class CheckResult {
    /** ordered from best to worst: {@link #worst} keeps the later one */
    public enum Verdict { PASS, SKIP, WARN, FAIL }

    public final Verdict verdict;
    public final String detail;

    public CheckResult(Verdict verdict, String detail) {
        this.verdict = verdict;
        this.detail = detail == null ? "" : detail;
    }

    public static CheckResult pass(String fmt, Object... args) {
        return new CheckResult(Verdict.PASS, String.format(Locale.US, fmt, args));
    }

    public static CheckResult fail(String fmt, Object... args) {
        return new CheckResult(Verdict.FAIL, String.format(Locale.US, fmt, args));
    }

    public static CheckResult warn(String fmt, Object... args) {
        return new CheckResult(Verdict.WARN, String.format(Locale.US, fmt, args));
    }

    public static CheckResult skip(String fmt, Object... args) {
        return new CheckResult(Verdict.SKIP, String.format(Locale.US, fmt, args));
    }

    public boolean passed() {
        return verdict == Verdict.PASS;
    }

    public boolean failed() {
        return verdict == Verdict.FAIL;
    }

    /** a check that ran to the end (PASS / WARN) and may be confirmed by a person; SKIP / aborted / FAIL may not */
    public boolean confirmable() {
        return verdict == Verdict.PASS || verdict == Verdict.WARN;
    }

    /** the worse of two results (FAIL > WARN > SKIP > PASS); details of the same verdict are joined */
    public static CheckResult worst(CheckResult a, CheckResult b) {
        if (a == null) {
            return b;
        }
        if (b == null) {
            return a;
        }
        if (a.verdict == b.verdict) {
            if (a.detail.isEmpty() || b.detail.isEmpty()) {
                return new CheckResult(a.verdict, a.detail + b.detail);
            }
            return new CheckResult(a.verdict, a.detail + "; " + b.detail);
        }
        return a.verdict.ordinal() > b.verdict.ordinal() ? a : b;
    }

    @Override
    public String toString() {
        return verdict + (detail.isEmpty() ? "" : ": " + detail);
    }
}
