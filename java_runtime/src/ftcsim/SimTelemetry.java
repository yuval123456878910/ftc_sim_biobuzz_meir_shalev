package ftcsim;

import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

/** Shows telemetry in the simulator's Telemetry panel (like the Driver Station). */
public class SimTelemetry implements Telemetry {
    private final List<Object> lines = new ArrayList<>();   // LineImpl
    private final List<String> logLines = new ArrayList<>();
    private boolean autoClear = true;
    private String capSep = " : ", itemSep = " | ";
    private int logCapacity = 9;
    private Log.DisplayOrder logOrder = Log.DisplayOrder.OLDEST_FIRST;

    static String fmt(Object v) {
        if (v instanceof Double || v instanceof Float) return String.format("%.3f", ((Number) v).doubleValue());
        return String.valueOf(v);
    }

    class ItemImpl implements Item {
        String caption; Object value; Func<?> producer; boolean retained; final LineImpl line;
        ItemImpl(LineImpl line, String caption, Object value) { this.line = line; this.caption = caption; this.value = value; }
        String render() { return caption + capSep + fmt(producer != null ? producer.value() : value); }
        public String getCaption() { return caption; }
        public Item setCaption(String c) { caption = c; return this; }
        public Item setValue(String f, Object... a) { value = String.format(f, a); producer = null; return this; }
        public Item setValue(Object v) { value = v; producer = null; return this; }
        public <T> Item setValue(Func<T> p) { producer = p; return this; }
        public Item setRetained(Boolean r) { retained = r != null && r; return this; }
        public boolean isRetained() { return retained || producer != null; }
        public Item addData(String c, String f, Object... a) { return line.addData(c, f, a); }
        public Item addData(String c, Object v) { return line.addData(c, v); }
        public <T> Item addData(String c, Func<T> p) { return line.addData(c, p); }
    }

    class LineImpl implements Line {
        final String caption; final List<ItemImpl> items = new ArrayList<>(); final boolean single;
        LineImpl(String caption, boolean single) { this.caption = caption; this.single = single; }
        String render() {
            StringBuilder sb = new StringBuilder(caption);
            for (int i = 0; i < items.size(); i++) {
                if (i > 0 || caption.length() > 0) sb.append(i == 0 ? " " : itemSep);
                sb.append(items.get(i).render());
            }
            return sb.toString();
        }
        boolean retained() { for (ItemImpl i : items) if (i.isRetained()) return true; return false; }
        public Item addData(String c, String f, Object... a) { return add(c, String.format(f, a)); }
        public Item addData(String c, Object v) { return add(c, v); }
        public <T> Item addData(String c, Func<T> p) { ItemImpl i = (ItemImpl) add(c, null); i.producer = p; return i; }
        Item add(String c, Object v) { ItemImpl i = new ItemImpl(this, c, v); items.add(i); return i; }
    }

    private LineImpl newItemLine() { LineImpl l = new LineImpl("", true); lines.add(l); return l; }

    public Item addData(String caption, String format, Object... args) { return newItemLine().addData(caption, format, args); }
    public Item addData(String caption, Object value) { return newItemLine().addData(caption, value); }
    public <T> Item addData(String caption, Func<T> p) { return newItemLine().addData(caption, p); }
    public <T> Item addData(String caption, String format, Func<T> p) {
        return newItemLine().addData(caption, (Func<String>) () -> String.format(format, p.value()));
    }
    public boolean removeItem(Item item) {
        for (Object o : lines) if (((LineImpl) o).items.remove(item)) return true;
        return false;
    }
    public void clear() { lines.removeIf(o -> !((LineImpl) o).retained()); }
    public void clearAll() { lines.clear(); logLines.clear(); }
    public Object addAction(Runnable action) { return action; }
    public boolean removeAction(Object token) { return true; }
    public void speak(String text) { }
    public void speak(String text, String languageCode, String countryCode) { }
    public boolean update() {
        List<String> out = new ArrayList<>();
        for (Object o : lines) out.add(((LineImpl) o).render());
        if (!logLines.isEmpty()) {
            List<String> l = new ArrayList<>(logLines);
            if (logOrder == Log.DisplayOrder.NEWEST_FIRST) java.util.Collections.reverse(l);
            out.addAll(l);
        }
        Bridge.telemetry(out);
        if (autoClear) clear();
        return true;
    }
    /** Iterative OpModes: the SDK sends telemetry after each init()/loop() call, but an empty
     *  init_loop() leaves what init() showed on the Driver Station. */
    public void autoUpdate() {
        if (!lines.isEmpty() || !logLines.isEmpty()) update();
    }

    public Line addLine() { LineImpl l = new LineImpl("", false); lines.add(l); return l; }
    public Line addLine(String caption) { LineImpl l = new LineImpl(caption, false); lines.add(l); return l; }
    public boolean removeLine(Line line) { return lines.remove(line); }
    public boolean isAutoClear() { return autoClear; }
    public void setAutoClear(boolean b) { autoClear = b; }
    public int getMsTransmissionInterval() { return 250; }
    public void setMsTransmissionInterval(int ms) { }
    public String getItemSeparator() { return itemSep; }
    public void setItemSeparator(String s) { itemSep = s; }
    public String getCaptionValueSeparator() { return capSep; }
    public void setCaptionValueSeparator(String s) { capSep = s; }
    public void setDisplayFormat(DisplayFormat f) { }

    private final Log log = new Log() {
        public void add(String entry) {
            logLines.add(entry);
            while (logLines.size() > logCapacity) logLines.remove(0);
        }
        public void add(String format, Object... args) { add(String.format(format, args)); }
        public void clear() { logLines.clear(); }
        public int getCapacity() { return logCapacity; }
        public void setCapacity(int c) { logCapacity = c; }
        public DisplayOrder getDisplayOrder() { return logOrder; }
        public void setDisplayOrder(DisplayOrder o) { logOrder = o; }
    };
    public Log log() { return log; }
}
