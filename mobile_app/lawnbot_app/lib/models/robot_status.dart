import 'gps_status.dart';

class RobotStatus {
  final String mode;
  /// Battery percentage, or null when the robot does not report a valid one
  /// (the bridge omits the key if the battery sensor is not connected).
  final int? battery;
  final String alert;

  /// The bridge remembers an e-stop (the robot was lifted, or someone sent
  /// /estop true) until it is released, and reports it in robot/status "estop".
  /// Unlike the "lifted" alert (about 5 s) it lasts while the robot stays stopped.
  final bool estop;
  final bool blade;
  final bool trimmer;
  final bool charging;

  /// "Forced cut" request accepted by the robot: overrides ONLY the grass
  /// detection condition of the blade. Optional key `force_cut`.
  final bool forceCut;

  /// What the motors are really doing (`blade`/`trimmer` above are what was
  /// requested and accepted; a requested motor may be off because a safety
  /// condition is not met). Optional keys `blade_running`/`trimmer_running`.
  final bool bladeRunning;
  final bool trimmerRunning;

  /// Text of the robot's /blade/status explaining why each motor runs or not
  /// (see parseBladeStatus). Optional key `blade_status`.
  final String? bladeStatus;

  /// Status of the fence reported by the robot (/geofence/status): "OK",
  /// "INVALID:<reason>", "WAITING_CONVERSION", "NO_POSE" or "NO_POLYGON".
  /// Null if the robot does not report it.
  final String? geofenceStatus;

  /// GPS: where robot/position comes from and the receiver's quality
  /// (optional keys `position_source` and `gps`).
  final GpsStatus gps;

  /// Global mode reported by the robot (key `global_mode`): "gps" (default,
  /// always after a restart) or "test" (no GPS fence: a local rectangle in
  /// odometry). Independent of [mode] (manual / auto_*).
  final String globalMode;

  /// Size [m] of the local test rectangle (key `test_area`), only in test mode.
  final double? testAreaWidth;
  final double? testAreaLength;

  /// "Cortar en automático" (key `auto_cut`, true by default): in auto_random
  /// / auto_parallel the robot requests the blade, in auto_perimeter the
  /// trimmer, by itself (still subject to every safety condition).
  final bool autoCut;

  /// Obstacle avoidance by potential field (key `potential_field`): "off",
  /// "waiting_mode" (on, but the mode is not auto_random / auto_parallel),
  /// "on", "avoiding" or "yield". Null if the robot does not report it.
  final String? potentialField;

  const RobotStatus({
    required this.mode,
    required this.battery,
    required this.alert,
    this.estop = false,
    this.blade = false,
    this.trimmer = false,
    this.charging = false,
    this.forceCut = false,
    this.bladeRunning = false,
    this.trimmerRunning = false,
    this.bladeStatus,
    this.geofenceStatus,
    this.gps = GpsStatus.unknown,
    this.globalMode = 'gps',
    this.testAreaWidth,
    this.testAreaLength,
    this.autoCut = true,
    this.potentialField,
  });

  factory RobotStatus.fromJson(Map<String, dynamic> json) {
    return RobotStatus(
      mode: json['mode'] as String? ?? 'idle',
      battery: (json['battery'] as num?)?.toInt(),
      alert: json['alert'] as String? ?? 'none',
      estop: json['estop'] as bool? ?? false,
      blade: json['blade'] as bool? ?? false,
      trimmer: json['trimmer'] as bool? ?? false,
      charging: json['charging'] as bool? ?? false,
      forceCut: json['force_cut'] as bool? ?? false,
      bladeRunning: json['blade_running'] as bool? ?? false,
      trimmerRunning: json['trimmer_running'] as bool? ?? false,
      bladeStatus: json['blade_status'] as String?,
      geofenceStatus: json['geofence'] as String?,
      gps: GpsStatus.fromStatusJson(json),
      globalMode: json['global_mode'] == 'test' ? 'test' : 'gps',
      testAreaWidth: ((json['test_area'] as Map?)?['width'] as num?)?.toDouble(),
      testAreaLength: ((json['test_area'] as Map?)?['length'] as num?)?.toDouble(),
      autoCut: json['auto_cut'] as bool? ?? true,
      potentialField: json['potential_field'] as String?,
    );
  }

  Map<String, dynamic> toJson() => {
        'mode': mode,
        if (battery != null) 'battery': battery,
        'alert': alert,
        'estop': estop,
        'blade': blade,
        'trimmer': trimmer,
        'charging': charging,
        'force_cut': forceCut,
        'blade_running': bladeRunning,
        'trimmer_running': trimmerRunning,
        if (bladeStatus != null) 'blade_status': bladeStatus,
        if (geofenceStatus != null) 'geofence': geofenceStatus,
        ...gps.toStatusJson(),
        'global_mode': globalMode,
        'auto_cut': autoCut,
        if (potentialField != null) 'potential_field': potentialField,
        if (testAreaWidth != null && testAreaLength != null)
          'test_area': {'width': testAreaWidth, 'length': testAreaLength},
      };

  /// The potential field is switched on (whether or not it is acting now).
  bool get potentialFieldEnabled =>
      potentialField != null && potentialField != 'off';

  /// Test mode (no GPS fence): the app shows a permanent banner.
  bool get isTestMode => globalMode == 'test';

  /// The "Liberar parada de emergencia" button shows while this is true: the
  /// bridge reports an e-stop, or the alert says so (`estop`, or the one-shot
  /// `lifted` event, which the bridge also remembers in [estop]).
  bool get isEmergencyStopped =>
      estop || alert == 'estop' || alert == 'lifted';

  /// Really outside the fence (red): the safety gate stops automatic modes.
  bool get isOutsideFence => alert == 'outside_fence';

  /// Soft notice (amber): within the fence's inner margin, near the edge.
  bool get isNearFenceEdge => alert == 'geofence_breach';

  bool get isAutonomous => mode.startsWith('auto_');

  /// The robot attends blade/trimmer requests in manual and automatic modes
  /// only (idle/stop or a lost mode heartbeat switch them off).
  bool get canUseActuators => mode == 'manual' || isAutonomous;
}
