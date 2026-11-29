import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:robotmapapp/models/gps_status.dart';
import 'package:robotmapapp/models/robot_status.dart';
import 'package:robotmapapp/theme/robo_theme.dart';
import 'package:robotmapapp/widgets/gps_indicator.dart';

void main() {
  // What the bridge sends with the receiver seen on the Pi (5 sats, eph ~22 m).
  final piStatus = {
    'mode': 'auto_parallel',
    'alert': 'none',
    'position_source': 'gps_raw',
    'gps': {'mode': 3, 'sats': 5, 'hdop': 1.84, 'eph': 22.0, 'quality': 'fair'},
  };

  group('GpsStatus', () {
    test('parses position_source and the gps object', () {
      final gps = RobotStatus.fromJson(piStatus).gps;
      expect(gps.positionSource, 'gps_raw');
      expect(gps.mode, 3);
      expect(gps.sats, 5);
      expect(gps.hdop, 1.84);
      expect(gps.eph, 22.0);
      expect(gps.quality, GpsQuality.fair);
      expect(gps.shortLabel, '5 sat ±22 m');
    });

    test('older bridges without gps keys: unknown, grey', () {
      final gps = RobotStatus.fromJson({'mode': 'idle'}).gps;
      expect(gps.isEmpty, isTrue);
      expect(gps.quality, GpsQuality.unknown);
      expect(gpsColorFor(gps.quality), RoboColors.muted);
      expect(gps.shortLabel, 'GPS');
    });

    test('no fix reads "sin fix"', () {
      final gps = GpsStatus.fromStatusJson({
        'position_source': 'none',
        'gps': {'mode': 1, 'quality': 'bad'},
      });
      expect(gps.shortLabel, 'sin fix');
      expect(gps.quality, GpsQuality.bad);
    });

    test('integer hdop/eph from JSON are accepted', () {
      final gps = GpsStatus.fromStatusJson({
        'gps': {'mode': 3, 'sats': 9, 'hdop': 1, 'eph': 4, 'quality': 'good'},
      });
      expect((gps.hdop, gps.eph), (1.0, 4.0));
    });

    test('round-trips through RobotStatus.toJson', () {
      final again = RobotStatus.fromJson(RobotStatus.fromJson(piStatus).toJson());
      expect(again.gps.positionSource, 'gps_raw');
      expect(again.gps.sats, 5);
      expect(again.gps.quality, GpsQuality.fair);
      expect(RobotStatus.fromJson({}).toJson().containsKey('gps'), isFalse);
    });

    test('detail lists source, fix, satellites, HDOP and error', () {
      final detail = RobotStatus.fromJson(piStatus).gps.detail;
      expect(detail, contains('GPS crudo'));
      expect(detail, contains('Fix: 3D'));
      expect(detail, contains('Satélites usados: 5'));
      expect(detail, contains('HDOP: 1.84'));
      expect(detail, contains('±22.0 m'));
    });
  });

  group('GpsIndicator', () {
    test('green / amber / red', () {
      expect(gpsColorFor(GpsQuality.good), RoboColors.success);
      expect(gpsColorFor(GpsQuality.fair), RoboColors.warning);
      expect(gpsColorFor(GpsQuality.bad), RoboColors.error);
    });

    testWidgets('paints the icon with the quality color and shows the label',
        (tester) async {
      for (final (quality, color) in [
        ('good', RoboColors.success),
        ('fair', RoboColors.warning),
        ('bad', RoboColors.error),
      ]) {
        final gps = GpsStatus.fromStatusJson({
          'position_source': 'fused',
          'gps': {'mode': 3, 'sats': 8, 'eph': 3.0, 'quality': quality},
        });
        await tester.pumpWidget(MaterialApp(home: Scaffold(body: GpsIndicator(gps: gps))));
        final icon = tester.widget<Icon>(find.byKey(const Key('gps_icon')));
        expect(icon.color, color, reason: quality);
        expect(find.text('8 sat ±3 m'), findsOneWidget);
      }
    });

    testWidgets('tap shows the detail', (tester) async {
      await tester.pumpWidget(MaterialApp(
          home: Scaffold(body: Center(child: GpsIndicator(gps: RobotStatus.fromJson(piStatus).gps)))));
      await tester.tap(find.byKey(const Key('status_gps')));
      await tester.pump(const Duration(milliseconds: 300));
      expect(find.textContaining('Satélites usados: 5'), findsOneWidget);
    });
  });
}
