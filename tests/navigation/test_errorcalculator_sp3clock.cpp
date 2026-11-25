// test_errorcalculator_sp3clock.cpp — ErrorCalculator::correctSp3ClockL3toL1() для GPS
#include <gtest/gtest.h>
#include <QtCore/QDateTime>

#define private public
#include "modules/NavigationSolver/ErrorCalculator/errorcalculator.h"
#undef private

// Часы SP3 GPS (ионосферно-свободная комбинация, L3) приводятся к L1 бортовым TGD так же, как бортовые часы:
//   (t)_L1 = t − T_GD — ИКД СДКМ ред. 2.0, И.2.2, ф. (И.3) ([ТП], решение 2026-11-25).
// Данные — G18 на 2026-03-10 10:30: часы SP3 −405.604315 мкс (Sta24092.sp3), T_GD = −0.838190317154D−08 с
// (Brdc0690.26n). Ожидание посчитано вручную (Python, Decimal): −405.604315·10⁻⁶ − (−8.38190317154·10⁻⁹) с.
TEST(ErrorCalculator_Sp3Clock, GpsL3ToL1SubtractsTgd) {
   Satellite sat;

   sat.setSystem(SatelliteSystem::TYPE::GPS);
   sat.setNumber(18);

   pipeline::Context          ctx; // ветка GPS данных DataManager не читает
   navsolver::ErrorCalculator ec;
   const QDateTime            t(QDate(2026, 3, 10), QTime(10, 30, 0));

   EXPECT_NEAR(ec.correctSp3ClockL3toL1(ctx, sat, t, -405.604315, -8.38190317154e-9, nullptr),
               -4.0559593309682846e-4, 1e-15);
}
