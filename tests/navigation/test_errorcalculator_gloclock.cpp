// test_errorcalculator_gloclock.cpp — ErrorCalculator::computeBroadcastClockL1() для ГЛОНАСС
#include <gtest/gtest.h>
#include <QtCore/QDateTime>

#define private public
#include "modules/NavigationSolver/ErrorCalculator/errorcalculator.h"
#undef private

// Бортовые часы ГЛОНАСС без поправок СДКМ, ИКД СДКМ ред. 2.0, И.2.3, ф. (И.4):
//   Δt_SV = −τn(t_b) + γn(t_b)·(t − t_b);
// в RINEX-nav ГЛОНАСС −τn — поле svClockBias, +γn — svRelativeFreqBias ([ТП]: спецификации RINEX в docs/ нет).
// Данные — запись R01 из Brdc0690.26g (t_b = 2026-03-10 00:15:00); tk и week_time заданы так, как их
// строит разбор inavFramework (navreader.cpp:845-848): week_time = (dayOfWeek − 1)·86400 + tk.
// Ожидание посчитано вручную (Python, Decimal): 1.61244533956e-4 + 9.09494701773e-13 · 900.
TEST(ErrorCalculator_GloClock, AppliesGammaNOverTimeSinceTb) {
   Satellite sat;

   sat.setSystem(SatelliteSystem::TYPE::GLONASS);
   sat.setNumber(1);

   rinex::NAV_RECORD navRec;

   navRec.clock.epoch              = QDateTime(QDate(2026, 3, 10), QTime(0, 15, 0));
   navRec.clock.svClockBias        = 1.61244533956e-4;
   navRec.clock.svRelativeFreqBias = 9.09494701773e-13;
   navRec.clock.tk                 = 30.0;
   navRec.clock.week_time          = 86400.0 + 30.0;

   const QDateTime t(QDate(2026, 3, 10), QTime(0, 30, 0));

   navsolver::ErrorCalculator ec;

   EXPECT_NEAR(ec.computeBroadcastClockL1(sat, navRec, t), 1.612453525012316e-4, 1e-15);
}
