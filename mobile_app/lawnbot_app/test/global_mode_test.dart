import 'dart:async';
import 'dart:convert';

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mqtt_client/mqtt_client.dart';
import 'package:provider/provider.dart';
import 'package:robotmapapp/config/mqtt_config.dart';
import 'package:robotmapapp/models/robot_status.dart';
import 'package:robotmapapp/providers/actuator_provider.dart';
import 'package:robotmapapp/providers/connection_provider.dart';
import 'package:robotmapapp/providers/coverage_map_provider.dart';
import 'package:robotmapapp/providers/geofence_provider.dart';
import 'package:robotmapapp/providers/robot_state_provider.dart';
import 'package:robotmapapp/providers/speed_limit_provider.dart';
import 'package:robotmapapp/screens/home_screen.dart';
import 'package:robotmapapp/theme/robo_theme.dart';
import 'package:robotmapapp/widgets/robo_bottom_nav.dart';

class _Robot extends RobotStateProvider {
  final RobotStatus st;
  _Robot(this.st);
  @override
  RobotStatus get currentStatus => st;
}

RobotStatus _status(Map<String, dynamic> extra) =>
    RobotStatus.fromJson({'mode': 'stop', 'alert': 'none', ...extra});

Future<List<(String, String)>> _pump(
    WidgetTester tester, RobotStatus status) async {
  tester.view.physicalSize = const Size(1080, 2400);
  tester.view.devicePixelRatio = 2.75;
  addTearDown(tester.view.reset);
  final sent = <(String, String)>[];
  final conn = ConnectionProvider(
    connectionStream: const Stream<bool>.empty(),
    connector: (_) async => true,
    requestState: () {},
    publisher: (topic, payload, {MqttQos qos = MqttQos.atMostOnce}) =>
        sent.add((topic, payload)),
  );
  await tester.pumpWidget(MultiProvider(
    providers: [
      ChangeNotifierProvider<RobotStateProvider>.value(value: _Robot(status)),
      ChangeNotifierProvider<ConnectionProvider>.value(value: conn),
      ChangeNotifierProvider(create: (_) => GeofenceProvider()),
      ChangeNotifierProvider(create: (_) => ActuatorProvider()),
      ChangeNotifierProvider(create: (_) => CoverageMapProvider()),
      ChangeNotifierProvider(create: (_) => SpeedLimitProvider()),
    ],
    child: MaterialApp(theme: roboTheme(), home: const HomeScreen()),
  ));
  await tester.pump(const Duration(seconds: 10));
  return sent;
}

Future<void> _openModeTab(WidgetTester tester) async {
  await tester.tap(find.descendant(
      of: find.byType(RoboBottomNav), matching: find.text('Modo')));
  await tester.pump(const Duration(seconds: 1));
}

Finder _segment(String label) => find.descendant(
    of: find.byKey(const Key('global_mode_selector')), matching: find.text(label));

Future<void> _unmount(WidgetTester tester) async {
  await tester.pumpWidget(const SizedBox());
  await tester.pump(const Duration(seconds: 10));
}

void main() {
  group('RobotStatus.global_mode', () {
    test('GPS por defecto (clave ausente o desconocida)', () {
      expect(_status({}).globalMode, 'gps');
      expect(_status({}).isTestMode, isFalse);
      expect(_status({'global_mode': 'otro'}).globalMode, 'gps');
    });

    test('modo prueba con el tamaño del área', () {
      final st = _status({
        'global_mode': 'test',
        'test_area': {'width': 4.0, 'length': 5},
      });
      expect(st.isTestMode, isTrue);
      expect((st.testAreaWidth, st.testAreaLength), (4.0, 5.0));
      final back = RobotStatus.fromJson(st.toJson());
      expect(back.globalMode, 'test');
      expect(back.testAreaLength, 5.0);
    });

    test('payload de robot/cmd/global_mode', () {
      expect(jsonDecode(globalModePayload('test')), {'mode': 'test'});
      expect(MqttConfig.topicCmdGlobalMode, 'robot/cmd/global_mode');
    });
  });

  testWidgets('el cartel solo aparece en modo prueba', (tester) async {
    await _pump(tester, _status({}));
    expect(find.byKey(const Key('test_mode_banner')), findsNothing);
    await _unmount(tester);

    await _pump(tester, _status({
      'global_mode': 'test',
      'test_area': {'width': 4.0, 'length': 4.0},
    }));
    expect(find.byKey(const Key('test_mode_banner')), findsOneWidget);
    expect(find.text('MODO PRUEBA – sin cerco GPS'), findsOneWidget);
    expect(find.textContaining('4 × 4 m'), findsOneWidget);
    await _unmount(tester);
  });

  testWidgets('pasar a Prueba pide confirmación; cancelar no envía nada',
      (tester) async {
    final sent = await _pump(tester, _status({}));
    await _openModeTab(tester);
    await tester.tap(_segment('Prueba'));
    await tester.pumpAndSettle();
    expect(find.text('¿Pasar a MODO PRUEBA?'), findsOneWidget);
    await tester.tap(find.byKey(const Key('test_mode_cancel')));
    await tester.pumpAndSettle();
    expect(sent.where((m) => m.$1 == MqttConfig.topicCmdGlobalMode), isEmpty);

    await tester.tap(_segment('Prueba'));
    await tester.pumpAndSettle();
    await tester.tap(find.byKey(const Key('test_mode_confirm')));
    await tester.pumpAndSettle();
    expect(sent, contains((MqttConfig.topicCmdGlobalMode, '{"mode":"test"}')));
    await _unmount(tester);
  });

  testWidgets('volver a GPS no pide confirmación', (tester) async {
    final sent = await _pump(tester, _status({'global_mode': 'test'}));
    await _openModeTab(tester);
    await tester.tap(_segment('GPS'));
    await tester.pumpAndSettle();
    expect(find.text('¿Pasar a MODO PRUEBA?'), findsNothing);
    expect(sent, contains((MqttConfig.topicCmdGlobalMode, '{"mode":"gps"}')));
    await _unmount(tester);
  });
}
