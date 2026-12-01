class MqttConfig {
  static const String broker = '10.183.212.234';
  static const int port = 1883;
  static const String clientId = 'robotcontrol_app';

  static const String topicCmdMove = 'robot/cmd/move';
  static const String topicCmdMode = 'robot/cmd/mode';
  static const String topicCmdGeofence = 'robot/cmd/geofence';
  static const String topicCmdActuator = 'robot/cmd/actuator';
  static const String topicCmdEstop = 'robot/cmd/estop';
  static const String topicCmdGlobalMode = 'robot/cmd/global_mode';
  static const String topicCmdAutoCut = 'robot/cmd/auto_cut';
  static const String topicCmdPotentialField = 'robot/cmd/potential_field';

  static const String topicPosition = 'robot/position';
  static const String topicStatus = 'robot/status';
  static const String topicMap = 'robot/map';
}
