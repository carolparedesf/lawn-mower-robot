import 'dart:convert';
import 'package:flutter/foundation.dart';
import 'package:mqtt_client/mqtt_client.dart';
import '../config/mqtt_config.dart';
import '../models/actuator_command.dart';
import '../models/robot_status.dart';
import '../services/mqtt_service.dart';

/// Payload of robot/cmd/auto_cut ("Cortar en automático").
String autoCutPayload(bool enabled) => jsonEncode({'enabled': enabled});

/// Publishes actuator commands. Holds no local state — the confirmed
/// on/off state always comes back from RobotStateProvider.currentStatus,
/// same pattern as ConnectionProvider.setMode.
class ActuatorProvider extends ChangeNotifier {
  final void Function(String topic, String payload, {MqttQos qos}) _publish;

  /// [publisher] is for tests (defaults to the MQTT service).
  ActuatorProvider({void Function(String topic, String payload, {MqttQos qos})? publisher})
      : _publish = publisher ?? MqttService.instance.publish;

  /// "Cortar en automático": lets the robot request the blade / trimmer by
  /// itself in the automatic modes. The switch shows what the robot reports.
  void setAutoCut(bool enabled) {
    _publish(MqttConfig.topicCmdAutoCut, autoCutPayload(enabled), qos: MqttQos.atLeastOnce);
  }

  void setActuators(
    RobotStatus current, {
    bool? blade,
    bool? trimmer,
    bool? charging,
    bool? forceCut,
  }) {
    final command = ActuatorCommand(
      blade: blade ?? current.blade,
      trimmer: trimmer ?? current.trimmer,
      charging: charging ?? current.charging,
      forceCut: forceCut ?? current.forceCut,
    );
    _publish(
      MqttConfig.topicCmdActuator,
      jsonEncode(command.toJson()),
      qos: MqttQos.atLeastOnce,
    );
  }

  void emergencyStop() {
    _publish(
      MqttConfig.topicCmdActuator,
      jsonEncode(
        const ActuatorCommand(
          blade: false,
          trimmer: false,
          charging: false,
        ).toJson(),
      ),
      qos: MqttQos.atLeastOnce,
    );
  }
}
