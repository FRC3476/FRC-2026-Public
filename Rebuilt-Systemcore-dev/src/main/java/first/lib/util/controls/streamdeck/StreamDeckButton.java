package first.lib.util.controls.streamdeck;

import java.util.function.BooleanSupplier;
import org.wpilib.command2.button.Trigger;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.BooleanSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringPublisher;

public class StreamDeckButton extends Trigger {

  private final int index;
  private final String key;
  private String active_background = "#000000";
  private String inactive_background = "#000000";
  private String active_foreground = "#FFFFFF";
  private String inactive_foreground = "#FFFFFF";
  private String active_text = "";
  private String inactive_text = "";
  private boolean active_set = false;
  private boolean inactive_set = false;
  private final BooleanPublisher activePublisher;
  private final StringPublisher configPublisher;
  private BooleanSupplier activeSupplier;
  private final NetworkTable table;
  private String cachedConfigString = "";
  private String configString = "";

  private static final BooleanSubscriber connectedSubscriber = StreamDeck.deckTable.getBooleanTopic("Connected")
      .subscribe(false);

  StreamDeckButton(int index, String key) {
    this(index, key, StreamDeck.deckTable.getSubTable("Button/" + index).getBooleanTopic(key).subscribe(false,
        PubSubOption.SEND_ALL, PubSubOption.pollStorage(20)));
  }

  private StreamDeckButton(int index, String key, BooleanSubscriber pressedSubscriber) {
    super(connectedAndPressed(pressedSubscriber));
    this.activeSupplier = pressedSubscriber::get;
    this.index = index;
    this.key = key;
    this.table = StreamDeck.deckTable.getSubTable("Button/" + index);
    this.configPublisher = table.getStringTopic("Appearance").publish();
    this.activePublisher = table.getBooleanTopic("Active").publish();
    updateConfigString();
    publishConfig();
  }

  private static BooleanSupplier connectedAndPressed(BooleanSubscriber pressedSubscriber) {
    return () -> {
      boolean sawPress = false;
      for (boolean pressed : pressedSubscriber.readQueueValues()) {
        if (pressed) {
          sawPress = true;
          break;
        }
      }
      boolean currentlyHeld = pressedSubscriber.get();
      return connectedSubscriber.get() && (sawPress || currentlyHeld);
    };
  }

  public void update() {
    publishConfig();
    activePublisher.set(activeSupplier.getAsBoolean());
  }

  private void publishConfig() {
    if (cachedConfigString.equals(configString))
      return;
    configPublisher.set(configString);
    cachedConfigString = configString;
  }

  public StreamDeckButton withActiveSupplier(BooleanSupplier activeSupplier) {
    this.activeSupplier = activeSupplier;
    return this;
  }

  private void setInactiveIfUnconfigured() {
    if (!this.inactive_set) {
      this.inactive_background = this.active_background;
      this.inactive_foreground = this.active_foreground;
      this.inactive_text = this.active_text;
    }
  }

  private void setActiveIfUnconfigured() {
    if (!this.active_set) {
      this.active_background = this.inactive_background;
      this.active_foreground = this.inactive_foreground;
      this.active_text = this.inactive_text;
    }
  }

  public StreamDeckButton withActiveConfig(String active_background, String active_foreground, String active_text) {
    this.active_background = active_background;
    this.active_foreground = active_foreground;
    this.active_text = active_text;
    this.active_set = true;
    updateConfigString();
    setInactiveIfUnconfigured();
    return this;
  }

  public StreamDeckButton withActiveConfig(StreamDeckButtonConfig activeConfig) {
    this.active_background = activeConfig.getBackground();
    this.active_foreground = activeConfig.getForeground();
    this.active_text = activeConfig.getText();
    this.active_set = true;
    updateConfigString();
    setInactiveIfUnconfigured();
    return this;
  }

  public StreamDeckButton withInactiveConfig(String inactive_background, String inactive_foreground,
      String inactive_text) {
    this.inactive_background = inactive_background;
    this.inactive_foreground = inactive_foreground;
    this.inactive_text = inactive_text;
    this.inactive_set = true;
    updateConfigString();
    setActiveIfUnconfigured();
    return this;
  }

  public StreamDeckButton withInactiveConfig(StreamDeckButtonConfig inactiveConfig) {
    this.inactive_background = inactiveConfig.getBackground();
    this.inactive_foreground = inactiveConfig.getForeground();
    this.inactive_text = inactiveConfig.getText();
    this.inactive_set = true;
    updateConfigString();
    setActiveIfUnconfigured();
    return this;
  }

  public StreamDeckButton withActiveBackground(String background) {
    this.active_background = background;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withInactiveBackground(String background) {
    this.inactive_background = background;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withActiveForeground(String foreground) {
    this.active_foreground = foreground;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withInactiveForeground(String foreground) {
    this.inactive_foreground = foreground;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withActiveText(String text) {
    this.active_text = text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withInactiveText(String text) {
    this.inactive_text = text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withSVG(String text) {
    this.active_text = "SVG:" + text;
    this.inactive_text = "SVG:" + text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withActiveSVG(String text) {
    this.active_text = "SVG:" + text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withInactiveSVG(String text) {
    this.inactive_text = "SVG:" + text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withImage(String text) {
    this.active_text = "assets/" + text;
    this.inactive_text = "assets/" + text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withActiveImage(String text) {
    this.active_text = "assets/" + text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withInactiveImage(String text) {
    this.inactive_text = "assets/" + text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withText(String text) {
    this.active_text = text;
    this.inactive_text = text;
    updateConfigString();
    return this;
  }

  public StreamDeckButton withInactiveActiveText(StreamDeckButtonConfig inactive, StreamDeckButtonConfig active,
      String text) {
    this.active_background = active.getBackground();
    this.active_foreground = active.getForeground();
    this.inactive_background = inactive.getBackground();
    this.inactive_foreground = inactive.getForeground();
    this.active_text = text;
    this.inactive_text = text;
    this.active_set = true;
    this.inactive_set = true;
    updateConfigString();
    return this;
  }

  public int getIndex() {
    return index;
  }

  public String getKey() {
    return key;
  }

  private void updateConfigString() {
    StringBuilder sb = new StringBuilder();
    sb.append(key);
    sb.append("$&$");
    sb.append(active_background);
    sb.append("$&$");
    sb.append(inactive_background);
    sb.append("$&$");
    sb.append(active_foreground);
    sb.append("$&$");
    sb.append(inactive_foreground);
    sb.append("$&$");
    sb.append(active_text);
    sb.append("$&$");
    sb.append(inactive_text);
    configString = sb.toString();
  }
}
