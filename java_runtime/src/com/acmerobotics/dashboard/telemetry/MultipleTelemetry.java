package com.acmerobotics.dashboard.telemetry;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Sends telemetry to several places. What it returns comes from the Driver Station one. */
public class MultipleTelemetry implements Telemetry {
    private final List<Telemetry> all = new ArrayList<>();
    public MultipleTelemetry(Telemetry... t) {
        for (Telemetry x : t) if (x instanceof ftcsim.SimTelemetry) all.add(0, x); else if (x != null) all.add(x);
    }
    public void addTelemetry(Telemetry t) { all.add(t); }
    public Item addData(String caption, String format, Object... args) { Item r = all.get(0).addData(caption, format, args); for (int i = 1; i < all.size(); i++) all.get(i).addData(caption, format, args); return r; }
    public Item addData(String caption, Object value) { Item r = all.get(0).addData(caption, value); for (int i = 1; i < all.size(); i++) all.get(i).addData(caption, value); return r; }
    public <T> Item addData(String caption, Func<T> valueProducer) { Item r = all.get(0).addData(caption, valueProducer); for (int i = 1; i < all.size(); i++) all.get(i).addData(caption, valueProducer); return r; }
    public <T> Item addData(String caption, String format, Func<T> valueProducer) { Item r = all.get(0).addData(caption, format, valueProducer); for (int i = 1; i < all.size(); i++) all.get(i).addData(caption, format, valueProducer); return r; }
    public boolean removeItem(Item item) { boolean r = all.get(0).removeItem(item); for (int i = 1; i < all.size(); i++) all.get(i).removeItem(item); return r; }
    public void clear() { for (Telemetry t : all) t.clear(); }
    public void clearAll() { for (Telemetry t : all) t.clearAll(); }
    public Object addAction(Runnable action) { Object r = all.get(0).addAction(action); for (int i = 1; i < all.size(); i++) all.get(i).addAction(action); return r; }
    public boolean removeAction(Object token) { boolean r = all.get(0).removeAction(token); for (int i = 1; i < all.size(); i++) all.get(i).removeAction(token); return r; }
    public void speak(String text) { for (Telemetry t : all) t.speak(text); }
    public void speak(String text, String languageCode, String countryCode) { for (Telemetry t : all) t.speak(text, languageCode, countryCode); }
    public boolean update() { boolean r = all.get(0).update(); for (int i = 1; i < all.size(); i++) all.get(i).update(); return r; }
    public Line addLine() { Line r = all.get(0).addLine(); for (int i = 1; i < all.size(); i++) all.get(i).addLine(); return r; }
    public Line addLine(String lineCaption) { Line r = all.get(0).addLine(lineCaption); for (int i = 1; i < all.size(); i++) all.get(i).addLine(lineCaption); return r; }
    public boolean removeLine(Line line) { boolean r = all.get(0).removeLine(line); for (int i = 1; i < all.size(); i++) all.get(i).removeLine(line); return r; }
    public boolean isAutoClear() { boolean r = all.get(0).isAutoClear(); for (int i = 1; i < all.size(); i++) all.get(i).isAutoClear(); return r; }
    public void setAutoClear(boolean autoClear) { for (Telemetry t : all) t.setAutoClear(autoClear); }
    public int getMsTransmissionInterval() { int r = all.get(0).getMsTransmissionInterval(); for (int i = 1; i < all.size(); i++) all.get(i).getMsTransmissionInterval(); return r; }
    public void setMsTransmissionInterval(int msTransmissionInterval) { for (Telemetry t : all) t.setMsTransmissionInterval(msTransmissionInterval); }
    public String getItemSeparator() { String r = all.get(0).getItemSeparator(); for (int i = 1; i < all.size(); i++) all.get(i).getItemSeparator(); return r; }
    public void setItemSeparator(String itemSeparator) { for (Telemetry t : all) t.setItemSeparator(itemSeparator); }
    public String getCaptionValueSeparator() { String r = all.get(0).getCaptionValueSeparator(); for (int i = 1; i < all.size(); i++) all.get(i).getCaptionValueSeparator(); return r; }
    public void setCaptionValueSeparator(String captionValueSeparator) { for (Telemetry t : all) t.setCaptionValueSeparator(captionValueSeparator); }
    public void setDisplayFormat(DisplayFormat displayFormat) { for (Telemetry t : all) t.setDisplayFormat(displayFormat); }
    public Log log() { Log r = all.get(0).log(); for (int i = 1; i < all.size(); i++) all.get(i).log(); return r; }
}
