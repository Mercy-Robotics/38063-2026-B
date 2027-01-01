package org.firstinspires.ftc.teamcode.sim.auto;

import org.junit.runner.JUnitCore;
import org.junit.runner.Result;
import org.junit.runner.notification.Failure;

/** Lab only: runs the n-th test class of the list {@code -Dtests=a,b,c}. */
public final class LabTests {
    private LabTests() {
    }

    public static void main(String[] a) throws Exception {
        String[] all = System.getProperty("tests").split(",");
        int n = Integer.parseInt(a[0]) - 1;
        Result r = JUnitCore.runClasses(Class.forName("org.firstinspires.ftc.teamcode." + all[n]));
        StringBuilder s = new StringBuilder();
        for (Failure f : r.getFailures()) {
            System.out.println(f.getTrace());
            s.append(" | ").append(f.getDescription().getMethodName()).append(": ").append(String.valueOf(f.getMessage()).split("\n")[0]);
        }
        System.out.println(all[n] + " " + r.getRunCount() + " run " + r.getFailureCount() + " failed" + s);
        System.exit(0);
    }
}
