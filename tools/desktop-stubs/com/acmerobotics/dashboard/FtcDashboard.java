package com.acmerobotics.dashboard;
import org.firstinspires.ftc.robotcore.external.Telemetry;
public class FtcDashboard {
  public static FtcDashboard getInstance() { return null; }
  public Telemetry getTelemetry() { return null; }
  public void addConfigVariable(String c, String n, com.acmerobotics.dashboard.config.ValueProvider p) {}
  public void removeConfigVariable(String c, String n) {}
  public void updateConfig() {}
  public boolean isEnabled() { return false; }
  public void startCameraStream(Object s, double fps) {}
  public void stopCameraStream() {}
}
