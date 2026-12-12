package org.firstinspires.ftc.robotcore.external;

public interface Telemetry {
    enum DisplayFormat { CLASSIC, MONOSPACE, HTML }

    interface Item {
        String getCaption();
        Item setCaption(String caption);
        Item setValue(String format, Object... args);
        Item setValue(Object value);
        <T> Item setValue(Func<T> valueProducer);
        Item setRetained(Boolean retained);
        boolean isRetained();
        Item addData(String caption, String format, Object... args);
        Item addData(String caption, Object value);
        <T> Item addData(String caption, Func<T> valueProducer);
    }

    interface Line {
        Item addData(String caption, String format, Object... args);
        Item addData(String caption, Object value);
        <T> Item addData(String caption, Func<T> valueProducer);
    }

    interface Log {
        enum DisplayOrder { NEWEST_FIRST, OLDEST_FIRST }
        void add(String entry);
        void add(String format, Object... args);
        void clear();
        int getCapacity();
        void setCapacity(int capacity);
        DisplayOrder getDisplayOrder();
        void setDisplayOrder(DisplayOrder order);
    }

    Item addData(String caption, String format, Object... args);
    Item addData(String caption, Object value);
    <T> Item addData(String caption, Func<T> valueProducer);
    <T> Item addData(String caption, String format, Func<T> valueProducer);
    boolean removeItem(Item item);
    void clear();
    void clearAll();
    Object addAction(Runnable action);
    boolean removeAction(Object token);
    void speak(String text);
    void speak(String text, String languageCode, String countryCode);
    boolean update();
    Line addLine();
    Line addLine(String lineCaption);
    boolean removeLine(Line line);
    boolean isAutoClear();
    void setAutoClear(boolean autoClear);
    int getMsTransmissionInterval();
    void setMsTransmissionInterval(int msTransmissionInterval);
    String getItemSeparator();
    void setItemSeparator(String itemSeparator);
    String getCaptionValueSeparator();
    void setCaptionValueSeparator(String captionValueSeparator);
    void setDisplayFormat(DisplayFormat displayFormat);
    Log log();
}
