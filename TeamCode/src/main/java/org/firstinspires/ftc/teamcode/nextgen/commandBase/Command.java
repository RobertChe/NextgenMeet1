package org.firstinspires.ftc.teamcode.nextgen.commandBase;

public interface Command {
    void start();
    void execute();
    void end();
    boolean isFinished();
}
