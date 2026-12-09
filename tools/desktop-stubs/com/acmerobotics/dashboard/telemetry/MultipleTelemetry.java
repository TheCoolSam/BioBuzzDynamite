package com.acmerobotics.dashboard.telemetry;
import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;
// Desktop compile stub only.
public class MultipleTelemetry implements Telemetry {
  public MultipleTelemetry(Telemetry... t) {}
  public Item addData(String a, String b, Object... c) { return null; }
  public Item addData(String a, Object b) { return null; }
  public <T> Item addData(String a, Func<T> b) { return null; }
  public <T> Item addData(String a, String b, Func<T> c) { return null; }
  public boolean removeItem(Item i) { return false; }
  public void clear() {}
  public void clearAll() {}
  public Object addAction(Runnable r) { return null; }
  public boolean removeAction(Object o) { return false; }
  public void speak(String s) {}
  public void speak(String s, String a, String b) {}
  public boolean update() { return true; }
  public Line addLine() { return null; }
  public Line addLine(String s) { return null; }
  public boolean removeLine(Line l) { return false; }
  public boolean isAutoClear() { return true; }
  public void setAutoClear(boolean b) {}
  public int getMsTransmissionInterval() { return 0; }
  public void setMsTransmissionInterval(int i) {}
  public String getItemSeparator() { return ""; }
  public void setItemSeparator(String s) {}
  public String getCaptionValueSeparator() { return ""; }
  public void setCaptionValueSeparator(String s) {}
  public void setDisplayFormat(DisplayFormat f) {}
  public Log log() { return null; }
}
