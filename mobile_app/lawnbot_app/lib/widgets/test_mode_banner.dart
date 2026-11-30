import 'package:flutter/material.dart';
import 'package:provider/provider.dart';
import '../providers/robot_state_provider.dart';
import '../theme/robo_theme.dart';

/// Permanent, high-visibility banner while the robot reports the global test
/// mode (robot/status.global_mode == "test"): no GPS fence, only a local
/// rectangle measured by odometry. Hidden in GPS mode.
class TestModeBanner extends StatelessWidget {
  const TestModeBanner({super.key});

  @override
  Widget build(BuildContext context) {
    final status = context.watch<RobotStateProvider>().currentStatus;
    if (!status.isTestMode) return const SizedBox.shrink();
    final w = status.testAreaWidth;
    final l = status.testAreaLength;
    final area = (w != null && l != null)
        ? 'Área local de ${_fmt(w)} × ${_fmt(l)} m delante del robot'
        : 'Área local delante del robot';

    return Container(
      key: const Key('test_mode_banner'),
      width: double.infinity,
      color: RoboColors.warning,
      padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 10),
      child: Row(
        children: [
          const Icon(Icons.science, color: Colors.black, size: 26),
          const SizedBox(width: 10),
          Expanded(
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                const Text(
                  'MODO PRUEBA – sin cerco GPS',
                  style: TextStyle(
                    fontWeight: FontWeight.w800,
                    fontSize: 16,
                    color: Colors.black,
                  ),
                ),
                Text(
                  area,
                  style: const TextStyle(fontSize: 12, color: Colors.black),
                ),
              ],
            ),
          ),
        ],
      ),
    );
  }

  static String _fmt(double v) =>
      v == v.roundToDouble() ? v.toStringAsFixed(0) : v.toStringAsFixed(1);
}
