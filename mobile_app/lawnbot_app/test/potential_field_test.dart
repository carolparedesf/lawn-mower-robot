import 'dart:convert';

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mqtt_client/mqtt_client.dart';
import 'package:provider/provider.dart';
import 'package:robotmapapp/config/mqtt_config.dart';
import 'package:robotmapapp/models/robot_status.dart';
import 'package:robotmapapp/providers/connection_provider.dart';
import 'package:robotmapapp/providers/robot_state_provider.dart';
import 'package:robotmapapp/screens/mode_screen.dart';
import 'package:robotmapapp/theme/robo_theme.dart';
import 'package:robotmapapp/widgets/potential_field_switch.dart';

class _Robot extends RobotStateProvider {
  final RobotStatus st;
  _Robot(this.st);
  @override
  RobotStatus get currentStatus => st;
}

RobotStatus _status(Map<String, dynamic> extra) =>
    RobotStatus.fromJson({'mode': 'stop', 'alert': 'none', ...extra});

Future<List<(String, String)>> _pump(WidgetTester tester, RobotStatus status) async {
  tester.view.physicalSize = const Size(1080, 2400);
  tester.view.devicePixelRatio = 2.75;
  addTearDown(tester.view.reset);
  final sent = <(String, String)>[];
  final conn = ConnectionProvider(
    connectionStream: const Stream<bool>.empty(),
    connector: (_) async => true,
    requestState: () {},
    publisher: (t, p, {MqttQos qos = MqttQos.atMostOnce}) => sent.add((t, p)),
  );
  await tester.pumpWidget(MultiProvider(
    providers: [
      ChangeNotifierProvider<RobotStateProvider>.value(value: _Robot(status)),
      ChangeNotifierProvider<ConnectionProvider>.value(value: conn),
    ],
    child: MaterialApp(
        theme: roboTheme(),
        home: Scaffold(body: ModeScreen(onSettingsTap: () {}, onNavigate: (_) {}))),
  ));
  await tester.pump();
  return sent;
}

Switch _sw(WidgetTester tester) =>
    tester.widget<Switch>(find.byKey(const Key('potential_field_switch')));

void main() {
  test('estado del campo potencial en robot/status', () {
    expect(_status({}).potentialField, isNull);
    expect(_status({}).potentialFieldEnabled, isFalse);                 // apagado por defecto
    expect(_status({'potential_field': 'off'}).potentialFieldEnabled, isFalse);
    for (final s in ['waiting_mode', 'on', 'avoiding', 'yield']) {
      expect(_status({'potential_field': s}).potentialFieldEnabled, isTrue, reason: s);
    }
    expect(RobotStatus.fromJson(_status({'potential_field': 'on'}).toJson()).potentialField, 'on');
    expect(jsonDecode(potentialFieldPayload(true)), {'enabled': true});
    expect(MqttConfig.topicCmdPotentialField, 'robot/cmd/potential_field');
    expect(PotentialFieldSwitch.stateLabel('avoiding'), 'Esquivando un obstáculo');
  });

  testWidgets('interruptor en la pestaña Modo, apagado por defecto', (tester) async {
    await _pump(tester, _status({'potential_field': 'off'}));
    expect(find.text('Esquivar obstáculos (campo potencial)'), findsOneWidget);
    expect(_sw(tester).value, isFalse);
  });

  testWidgets('prenderlo y apagarlo en vivo publica robot/cmd/potential_field', (tester) async {
    var sent = await _pump(tester, _status({'potential_field': 'off'}));
    await tester.tap(find.byKey(const Key('potential_field_switch')));
    await tester.pump();
    expect(sent, contains((MqttConfig.topicCmdPotentialField, '{"enabled":true}')));
    await tester.pumpWidget(const SizedBox());
    sent = await _pump(tester, _status({'potential_field': 'avoiding', 'mode': 'auto_random'}));
    expect(_sw(tester).value, isTrue);
    expect(find.textContaining('Esquivando un obstáculo'), findsOneWidget);
    await tester.tap(find.byKey(const Key('potential_field_switch')));
    await tester.pump();
    expect(sent, contains((MqttConfig.topicCmdPotentialField, '{"enabled":false}')));
  });
}
