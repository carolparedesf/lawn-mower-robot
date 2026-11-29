/// GPS state reported by the robot in robot/status: `position_source` and the
/// `gps` object {mode, sats, hdop, eph, quality} (bridge/gpsd_stream.py).
///
/// `quality` is decided by the robot with the same limits gps_node uses to
/// accept a fix (eph <= 8 m, HDOP <= 2.5): "good" (green), "fair" (amber) or
/// "bad" (red). The app only paints it.
enum GpsQuality { good, fair, bad, unknown }

class GpsStatus {
  /// "fused" (EKF + GPS), "gps_raw" (backup: raw gpsd fix) or "none".
  final String? positionSource;

  /// gpsd fix mode: 0/1 no fix, 2 = 2D, 3 = 3D.
  final int? mode;

  /// Satellites USED in the fix.
  final int? sats;
  final double? hdop;

  /// Horizontal error, 95 % [m].
  final double? eph;
  final GpsQuality quality;

  const GpsStatus({
    this.positionSource,
    this.mode,
    this.sats,
    this.hdop,
    this.eph,
    this.quality = GpsQuality.unknown,
  });

  static const GpsStatus unknown = GpsStatus();

  /// From the whole robot/status JSON. Missing keys stay null (older bridges
  /// do not send `gps`: quality is then unknown, painted grey).
  factory GpsStatus.fromStatusJson(Map<String, dynamic> json) {
    final gps = json['gps'];
    final g = gps is Map ? gps : const {};
    return GpsStatus(
      positionSource: json['position_source'] as String?,
      mode: (g['mode'] as num?)?.toInt(),
      sats: (g['sats'] as num?)?.toInt(),
      hdop: (g['hdop'] as num?)?.toDouble(),
      eph: (g['eph'] as num?)?.toDouble(),
      quality: parseGpsQuality(g['quality'] as String?),
    );
  }

  bool get isEmpty =>
      positionSource == null && mode == null && sats == null && hdop == null &&
      eph == null && quality == GpsQuality.unknown;

  /// Keys for RobotStatus.toJson (same shape the robot sends).
  Map<String, dynamic> toStatusJson() => {
        if (positionSource != null) 'position_source': positionSource,
        if (!isEmpty)
          'gps': {
            if (mode != null) 'mode': mode,
            if (sats != null) 'sats': sats,
            if (hdop != null) 'hdop': hdop,
            if (eph != null) 'eph': eph,
            if (quality != GpsQuality.unknown) 'quality': quality.name,
          },
      };

  /// Short text for the status strip, e.g. "5 sat ±22 m".
  String get shortLabel {
    if (mode != null && mode! < 2) return 'sin fix';
    final parts = <String>[
      if (sats != null) '$sats sat',
      if (eph != null) '±${eph!.round()} m',
    ];
    return parts.isEmpty ? 'GPS' : parts.join(' ');
  }

  /// Multi-line detail (tooltip / dialog).
  String get detail {
    final source = switch (positionSource) {
      'fused' => 'fusionada (EKF + GPS)',
      'gps_raw' => 'GPS crudo (sin fusión)',
      'none' => 'sin posición',
      _ => 'desconocida',
    };
    final fix = switch (mode) {
      null => 'sin datos',
      3 => '3D',
      2 => '2D',
      _ => 'sin fix',
    };
    return [
      'Posición: $source',
      'Fix: $fix',
      'Satélites usados: ${sats ?? '--'}',
      'HDOP: ${hdop?.toStringAsFixed(2) ?? '--'}',
      'Error horizontal: ${eph == null ? '--' : '±${eph!.toStringAsFixed(1)} m'}',
    ].join('\n');
  }
}

GpsQuality parseGpsQuality(String? value) => switch (value) {
      'good' => GpsQuality.good,
      'fair' => GpsQuality.fair,
      'bad' => GpsQuality.bad,
      _ => GpsQuality.unknown,
    };
