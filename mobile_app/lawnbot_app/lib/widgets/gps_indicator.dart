import 'package:flutter/material.dart';
import '../models/gps_status.dart';
import '../theme/robo_theme.dart';

/// Color of the GPS indicator: green good, amber fair, red bad, grey when the
/// robot does not report it.
Color gpsColorFor(GpsQuality quality) => switch (quality) {
      GpsQuality.good => RoboColors.success,
      GpsQuality.fair => RoboColors.warning,
      GpsQuality.bad => RoboColors.error,
      GpsQuality.unknown => RoboColors.muted,
    };

/// Satellite icon + "5 sat ±22 m" in the status strip. Tapping it shows the
/// detail (position source, fix, satellites used, HDOP, horizontal error).
class GpsIndicator extends StatelessWidget {
  final GpsStatus gps;

  const GpsIndicator({super.key, required this.gps});

  @override
  Widget build(BuildContext context) {
    final color = gpsColorFor(gps.quality);
    return Tooltip(
      message: gps.detail,
      triggerMode: TooltipTriggerMode.tap,
      showDuration: const Duration(seconds: 6),
      child: Padding(
        padding: const EdgeInsets.symmetric(horizontal: 8),
        child: Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            Icon(Icons.satellite_alt,
                key: const Key('gps_icon'), size: 20, color: color),
            const SizedBox(width: 4),
            Text(
              gps.shortLabel,
              key: const Key('status_gps'),
              style: const TextStyle(fontSize: 14, color: RoboColors.text),
            ),
          ],
        ),
      ),
    );
  }
}
