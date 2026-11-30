import 'package:flutter/material.dart';
import 'package:provider/provider.dart';
import '../providers/connection_provider.dart';
import '../providers/robot_state_provider.dart';
import '../theme/robo_theme.dart';

/// GPS / Prueba selector (global mode, independent of the submode). The
/// selected segment is what the robot reports, not a local choice. Switching
/// to Prueba asks for confirmation first; either change stops the robot.
class GlobalModeSelector extends StatelessWidget {
  const GlobalModeSelector({super.key});

  @override
  Widget build(BuildContext context) {
    final status = context.watch<RobotStateProvider>().currentStatus;
    final connection = context.read<ConnectionProvider>();
    final current = status.globalMode;

    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        const Text(
          'Modo global',
          style: TextStyle(
            fontWeight: FontWeight.w700,
            fontSize: 15,
            color: RoboColors.text,
          ),
        ),
        const SizedBox(height: 6),
        SizedBox(
          width: double.infinity,
          child: SegmentedButton<String>(
            key: const Key('global_mode_selector'),
            segments: const [
              ButtonSegment(
                value: 'gps',
                icon: Icon(Icons.satellite_alt),
                label: Text('GPS'),
              ),
              ButtonSegment(
                value: 'test',
                icon: Icon(Icons.science),
                label: Text('Prueba'),
              ),
            ],
            selected: {current},
            onSelectionChanged: (sel) async {
              final mode = sel.first;
              if (mode == current) return;
              if (mode == 'test' && !await confirmTestMode(context)) return;
              connection.setGlobalMode(mode);
            },
          ),
        ),
      ],
    );
  }

  /// Confirmation before entering test mode. True if the user accepts.
  static Future<bool> confirmTestMode(BuildContext context) async {
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('¿Pasar a MODO PRUEBA?'),
        content: const Text(
          'El robot deja de usar el cerco GPS. Usa un rectángulo local '
          '(por defecto 4 × 4 m) delante de donde está ahora, medido con la '
          'odometría.\n\n'
          'Siguen activos: parada de emergencia, bumpers, sonares, levantado, '
          'vuelco y timeouts de sensores. Los modos automáticos van hasta 0,3 m/s (0,5 solo en el impulso de arranque).\n\n'
          'El robot se detiene: después elegí el modo de nuevo.',
        ),
        actions: [
          TextButton(
            key: const Key('test_mode_cancel'),
            onPressed: () => Navigator.pop(ctx, false),
            child: const Text('Cancelar'),
          ),
          ElevatedButton(
            key: const Key('test_mode_confirm'),
            onPressed: () => Navigator.pop(ctx, true),
            child: const Text('Pasar a prueba'),
          ),
        ],
      ),
    );
    return ok ?? false;
  }
}
