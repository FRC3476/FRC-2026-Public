package first.lib.util.controls.elasticbutton;

import java.util.LinkedHashSet;
import java.util.Set;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableEntry;

public class ElasticTab {
  private Set<String> buttons = new LinkedHashSet<>();
  private final NetworkTable table;
  private final String tabKey;

  public ElasticTab(ElasticDashboard parent, String key) {
    tabKey = key;
    table = parent.getTable().getSubTable(tabKey);
  }

  public Trigger addPressButton(String key) {
    NetworkTableEntry entry = table.getEntry(key);
    entry.setBoolean(false);
    buttons.add(key);
    return new Trigger(() -> entry.getBoolean(false))
        .onTrue(Commands.runOnce(() -> entry.setBoolean(false)).withName("ElasticButtonReset_" + tabKey + "-" + key));
  }

  public Trigger addHoldButton(String key) {
    NetworkTableEntry entry = table.getEntry(key);
    entry.setBoolean(false);
    buttons.add(key);
    return new Trigger(() -> entry.getBoolean(false));
  }

  public Set<String> getButtons() {
    return buttons;
  }
}
