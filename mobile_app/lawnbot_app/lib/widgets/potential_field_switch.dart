import 'package:flutter/material.dart';
import 'package:provider/provider.dart';
import '../providers/connection_provider.dart';
import '../providers/robot_state_provider.dart';
import '../theme/robo_theme.dart';

/// "Esquivar obstáculos (campo potencial)": off by default, toggled live.
/// The value is what the robot reports (robot/status.potential_field).
class PotentialFieldSwitch extends StatelessWidget {
  const PotentialFieldSwitch({super.key});

  static String stateLabel(String? state) {
    switch (state) {
      case null:
        return 'Sin dato del robot';
      case 'off':
        return 'Apagado';
      case 'waiting_mode':
        return 'Activado: actúa en Aleatorio y Líneas paralelas';
      case 'on':
        return 'Activado';
      case 'avoiding':
        return 'Esquivando un obstáculo';
      case 'yield':
        return 'Trabado: cede el control unos segundos';
      default:
        return state;
    }
  }

  @override
  Widget build(BuildContext context) {
    final status = context.watch<RobotStateProvider>().currentStatus;
    final connection = context.read<ConnectionProvider>();
    final on = status.potentialFieldEnabled;

    return Container(
      key: const Key('potential_field_tile'),
      padding: const EdgeInsets.fromLTRB(16, 10, 8, 10),
      decoration: BoxDecoration(
        color: Colors.white,
        borderRadius: BorderRadius.circular(16),
        border: Border.all(color: RoboColors.border),
      ),
      child: Row(
        children: [
          Icon(Icons.radar, color: on ? RoboColors.primary : RoboColors.disabled),
          const SizedBox(width: 12),
          Expanded(
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                const Text(
                  'Esquivar obstáculos (campo potencial)',
                  style: TextStyle(
                    fontWeight: FontWeight.w600,
                    fontSize: 14,
                    color: RoboColors.text,
                  ),
                ),
                const SizedBox(height: 2),
                Text(
                  '${stateLabel(status.potentialField)} · sonares + cámara; '
                  'solo en Aleatorio y Líneas paralelas',
                  style: const TextStyle(fontSize: 12, color: RoboColors.textMuted),
                ),
              ],
            ),
          ),
          Switch(
            key: const Key('potential_field_switch'),
            value: on,
            onChanged: (v) => connection.setPotentialField(v),
          ),
        ],
      ),
    );
  }
}
