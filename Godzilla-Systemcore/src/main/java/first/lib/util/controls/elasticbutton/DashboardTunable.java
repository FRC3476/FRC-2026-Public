package first.lib.util.controls.elasticbutton;

import first.lib.util.LoggedTunableNumber;

/** Subsystem tuning values exposed in generated Elastic dashboards. */
public interface DashboardTunable {
  String getName();

  /** Standard tuning keys relative to {@code /Tuning/<subsystem name>/}. */
  String[] getStandardTunableKeys();

  /** Additional tuning values, each with its own fully qualified key. */
  LoggedTunableNumber[] getTunables();
}
