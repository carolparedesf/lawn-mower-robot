import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mqtt_client/mqtt_client.dart';
import 'package:provider/provider.dart';
import 'package:robotmapapp/config/mqtt_config.dart';
import 'package:robotmapapp/models/robot_status.dart';
import 'package:robotmapapp/providers/actuator_provider.dart';
import 'package:robotmapapp/providers/connection_provider.dart';
import 'package:robotmapapp/providers/robot_state_provider.dart';
import 'package:robotmapapp/screens/actuators_screen.dart';
import 'package:robotmapapp/theme/robo_theme.dart';

class _Robot extends RobotStateProvider {
  final RobotStatus st;
  _Robot(this.st);
  @override
  RobotStatus get currentStatus => st;
}

RobotStatus _status(Map<String, dynamic> extra) =>
    RobotStatus.fromJson({'mode': 'auto_random', 'alert': 'none', ...extra});

Future<List<(String, String)>> _pump(WidgetTester tester, RobotStatus status) async {
  tester.view.physicalSize = const Size(800, 2400);
  tester.view.devicePixelRatio = 1.0;
  addTearDown(tester.view.reset);
  final sent = <(String, String)>[];
  await tester.pumpWidget(MultiProvider(
    providers: [
      ChangeNotifierProvider<RobotStateProvider>.value(value: _Robot(status)),
      ChangeNotifierProvider<ActuatorProvider>(
          create: (_) => ActuatorProvider(
              publisher: (t, p, {MqttQos qos = MqttQos.atMostOnce}) => sent.add((t, p)))),
      ChangeNotifierProvider(create: (_) => ConnectionProvider()),
    ],
    child: MaterialApp(
        theme: roboTheme(),
        home: Scaffold(body: ActuatorsScreen(onSettingsTap: () {}))),
  ));
  await tester.pump();
  // el ListView construye solo lo visible: llevar el interruptor a la pantalla
  await tester.scrollUntilVisible(find.byKey(const Key('auto_cut_switch')), 200,
      scrollable: find.byType(Scrollable).first);
  await tester.pump();
  return sent;
}

Finder _switchIn(Key key) =>
    find.descendant(of: find.byKey(key), matching: find.byType(Switch));

void main() {
  test('auto_cut: true por defecto y se lee del robot', () {
    expect(_status({}).autoCut, isTrue);
    expect(_status({'auto_cut': false}).autoCut, isFalse);
    expect(RobotStatus.fromJson(_status({'auto_cut': false}).toJson()).autoCut, isFalse);
    expect(autoCutPayload(false), '{"enabled":false}');
    expect(MqttConfig.topicCmdAutoCut, 'robot/cmd/auto_cut');
  });

  testWidgets('interruptor "Cortar en automático" prendido por defecto', (tester) async {
    await _pump(tester, _status({}));
    expect(find.text('Cortar en automático'), findsOneWidget);
    final sw = tester.widget<Switch>(_switchIn(const Key('auto_cut_switch')));
    expect(sw.value, isTrue);
  });

  testWidgets('apagarlo publica robot/cmd/auto_cut', (tester) async {
    final sent = await _pump(tester, _status({}));
    await tester.tap(_switchIn(const Key('auto_cut_switch')));
    await tester.pump();
    expect(sent, contains((MqttConfig.topicCmdAutoCut, '{"enabled":false}')));
  });

  testWidgets('se puede cambiar tambien fuera de los modos (es una preferencia)', (tester) async {
    final sent = await _pump(tester, _status({'mode': 'idle', 'auto_cut': false}));
    final sw = tester.widget<Switch>(_switchIn(const Key('auto_cut_switch')));
    expect(sw.value, isFalse);
    expect(sw.onChanged, isNotNull);
    await tester.tap(_switchIn(const Key('auto_cut_switch')));
    await tester.pump();
    expect(sent, contains((MqttConfig.topicCmdAutoCut, '{"enabled":true}')));
  });
}
