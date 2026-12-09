// test_errorcalculator_residuals.cpp — ErrorCalculator::computeResidualErrors(): характеризация перед срезом Р7
#include <gtest/gtest.h>
#include <QtCore/QDateTime>
#include <QtMath>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <utility>
#include <vector>

#include <inav/Sp3>
#include <inav/RINEX>
#include <inav/Antex>
#include <inav/SBAS>

#define private public
#include "modules/IO/datamanager.h"
#include "modules/NavigationSolver/ErrorCalculator/errorcalculator.h"
#undef private

using namespace sbas;

namespace {
QDateTime at(const char* hms) {
   return QDateTime(QDate(2026, 3, 10), QTime::fromString(QString::fromLatin1(hms), "hh:mm:ss"));
}

sp3::SP3_RECORD sp3Rec(double xKm, double yKm, double zKm, double clockUs) {
   sp3::SP3_RECORD r;

   r.coord = COORD_XYZ(xKm, yKm, zKm);
   r.clock = clockUs;
   return r;
}

// Вырожденная орбита GPS: круговая экваториальная (e = i0 = ω = M0 = 0, поправки 0), t = t_oe → аргумент
// широты 0, долгота узла Ω_k = Ω0 − ω_e·t_oe; положение (√A²·cos Ω_k, √A²·sin Ω_k, 0) ([ТП]: из определения
// кеплеровых элементов, IS-GPS-200 в docs/ нет)
rinex::NAV_RECORD gpsNav(double toe, double omega0, double af0, double tgd, int iod) {
   rinex::NAV_RECORD n;

   n.sqrt_A                = 5153.7;
   n.Toe                   = toe;
   n.OMEGA0                = omega0;
   n.clock.epoch           = at("10:30:00"); // t_oc = t
   n.clock.svClockBias     = af0;
   n.TGD                   = tgd;
   n.IODE                  = iod;
   n.IODC                  = iod;
   return n;
}

// ГЛОНАСС при t = t_b: положение — из записи NAV, часы — −τn = svClockBias
rinex::NAV_RECORD gloNav(double xKm, double yKm, double zKm, double clockBias) {
   rinex::NAV_RECORD n;

   n.coord                    = COORD_XYZ(xKm, yKm, zKm);
   n.clock.epoch              = at("10:30:00");
   n.clock.svClockBias        = clockBias;
   n.clock.svRelativeFreqBias = 1.0e-12;
   return n;
}

// MT2 (FAST_CORRECTIONS_1) с IODP 3: PRC по порядковым номерам маски — пары {satNum, fc}
void addFast(io::SBASCorrectionStore& st, const QDateTime& recvTime, int iodf,
             std::initializer_list<std::pair<uint, double>> fcBySatNum) {
   auto m = std::make_shared<MSG_FAST_CORRECTIONS>();

   m->recvTime = recvTime;
   m->iodf     = iodf;
   m->iodp     = 3;

   for (const auto& [satNum, fc] : fcBySatNum) {
      MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION s;

      s.satNum = satNum;
      s.fc     = fc;
      m->satelites.push_back(s);
   }

   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_1].push_back(m);
}

// Сценарий: эпоха 2026-03-10 10:30:00 (вторник), одна точка, пять НКА
struct Scenario {
   QDateTime  t = at("10:30:00");
   Satellite  G01{ 1, SatelliteSystem::TYPE::GPS };
   Satellite  G02{ 2, SatelliteSystem::TYPE::GPS };
   Satellite  G03{ 3, SatelliteSystem::TYPE::GPS };
   Satellite  R01{ 1, SatelliteSystem::TYPE::GLONASS };
   Satellite  R02{ 2, SatelliteSystem::TYPE::GLONASS };
   GRID_POINT p;

   Scenario() {
      p.ecef = COORD_XYZ(1750000.0, 3200000.0, 5200000.0);
   }
};

// Входы сценария — SP3, NAV, DSB, СДКМ — и контекст: точка, видимые НКА
//   G01 — FC+LT; запись NAV 09:30 (IODE 10) заменяется записью 07:30 с IODE = IOD LT = 11 (другой a_f0);
//   G03 — только FC; G02 — нет NAV (пропуск); R01 — FC+LT code 0, DSB; R02 — без СДКМ.
void fillInputs(const Scenario& s, io::DataManager& dm, pipeline::Context& ctx) {
   const auto& [t, G01, G02, G03, R01, R02, p] = s;

   // SP3: координаты в км, часы в мкс
   dm.sp3File_ = std::make_unique<sp3::SP3_FILE>();
   auto& sp3AtT = dm.sp3File_->records[t];

   sp3AtT[G01] = sp3Rec(26560.62489, -0.0008, 0.0005, 120.003);
   sp3AtT[G02] = sp3Rec(15000.0, -15000.0, 15000.0, 10.0);
   sp3AtT[G03] = sp3Rec(0.0003, 26560.62279, 0.0004, -29.9995);
   sp3AtT[R01] = sp3Rec(10123.4553, 15234.5674, 18345.6791, -49.998);
   sp3AtT[R02] = sp3Rec(-12000.4998, 8000.2497, 20000.7501, 20.0004);

   // NAV GPS: t_oe — секунда недели t по настенному времени (2·86400 + 10·3600 + 30·60)
   const double toe      = 210600.0;
   const double omegaToe = ::constants::WGS84::omega * toe; // Ω_k = 0

   dm.rinexGpsFile_ = std::make_unique<rinex::RINEX_FILE>();
   auto& gpsNavs = dm.rinexGpsFile_->navRecords;

   gpsNavs[at("07:30:00")][G01] = gpsNav(toe, omegaToe, 1.2e-4, -5.0e-9, 11);
   gpsNavs[at("09:30:00")][G01] = gpsNav(toe, omegaToe, 1.0e-4, -5.0e-9, 10);
   gpsNavs[at("09:30:00")][G03] = gpsNav(toe, omegaToe + M_PI_2, -3.0e-5, 2.0e-9, 20); // Ω_k = π/2

   // NAV ГЛОНАСС: t_b = t
   dm.rinexGlonassFile_ = std::make_unique<rinex::RINEX_FILE>();
   auto& gloNavs = dm.rinexGlonassFile_->navRecords[t];

   gloNavs[R01] = gloNav(10123.456, 15234.567, 18345.678, -5.0e-5);
   gloNavs[R02] = gloNav(-12000.5, 8000.25, 20000.75, 2.0e-5);

   // DSB C1C−C2P, нс
   dm.glonassDcbL3L1_[R01] = 1.5;
   dm.glonassDcbL3L1_[R02] = -0.8;

   // СДКМ: маска (порядковые 1, 2, 3 → G01, G03, R01; IODP 3), два MT2 для RRC, MT25
   auto& st = dm.sbasStore_;
   {
      auto m = std::make_shared<MSG_PRN_MASK>();

      m->recvTime   = at("10:29:00");
      m->activePsps = { 1, 3, 38 };
      MSG_PRN_MASK::Satelite_PRN a; a.satId = 1; a.systemSat = PURPOSE_SYSTEM::GPS;
      MSG_PRN_MASK::Satelite_PRN b; b.satId = 3; b.systemSat = PURPOSE_SYSTEM::GPS;
      MSG_PRN_MASK::Satelite_PRN r; r.satId = 1; r.systemSat = PURPOSE_SYSTEM::GLONASS;
      m->satelites = { a, b, r };
      m->iodp      = 3;
      st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m);
   }

   // предыдущие PRC
   addFast(st, at("10:29:48"), 0, { { 1, 1.50 }, { 2, -0.40 }, { 3, -0.80 } });
   // текущие PRC: RRC·(t − t_of) = 0.12, −0.03, −0.06 м
   addFast(st, at("10:29:54"), 1, { { 1, 1.62 }, { 2, -0.43 }, { 3, -0.86 } });

   {
      auto m = std::make_shared<MSG_LONG_TERM_SATELLITE_ERROR_CORRECTIONS>();

      m->recvTime = at("10:29:30");
      VELOCITY_CODE_1 c1;
      c1.prn        = 1; c1.iode = 11; c1.iodp = 3; c1.t0 = 37800;
      c1.deltaEcef  = { 0.5, -0.3, 0.2 }; c1.deltaRoc = { 0.001, 0.002, -0.001 };
      c1.delta_a_f0 = 2.0e-9; c1.delta_a_f1 = 1.0e-11;
      m->satellites_code_1.push_back(c1);
      VELOCITY_CODE_0 c0;
      c0.prn        = 3; c0.iode = 7; c0.iodp = 3; c0.deltaEcef = { 0.3, 0.1, -0.2 };
      c0.delta_a_f0 = -1.0e-9;
      m->satellites_code_0.push_back(c0);
      st.parsed_[MESSAGE_TYPE::LONG_TERM_SATELLITE_ERROR_CORRECTIONS].push_back(m);
   }
   st.buildCorrectionIndex();

   ctx.dm     = &dm;
   ctx.gridPoints = { p };
   ctx.visibleSats[t][p] = { G01, G02, G03, R01, R02 };
}

struct Expected {
   Satellite sat;
   double    deltaSp3, deltaSdcm, residual;
   COORD_XYZ satEcef;
};

// Контрольные значения записей G01, G03, R01, R02 (в этом порядке) при ЦМ = ФЦА; посчитаны вручную (Python,
// Decimal), без кода EC:
//   ΔSP3 = (r_sp3 − r_nav)·LOS − c·(t_sp3,L1 − t_nav,L1), LOS — орт от r_obs к r_sp3;
//   часы L1: GPS t − T_GD (ИКД СДКМ ред. 2.0, И.2.2, ф. (И.3)), ГЛОНАСС t_sp3 + DSB и −τn (И.2.3, ф. (И.4));
//   ΔSDCM = (δΔr·LOS − c·δΔt) − PRC − RRC·(t − t_of) (И.2.1, И.2.4–И.2.6; знак FC — §7.6, ф. (2)),
//   t − t0 — секунда суток + 18 с минус t0; невязка = ΔSP3 − ΔSDCM; мастер-часы — среднее невязок GPS
//   (методика, шаг 8), итог = невязка − среднее.
std::vector<Expected> expectedRows(const Scenario& s) {
   return {
      { s.G01, 0.264291313269, -1.894531183092, 1.876718295709, { 26560624.89, -0.8, 0.5 } },
      { s.G03, -1.134614095058, 0.46, -1.876718295709, { 0.3, 26560622.79, 0.4 } },
      { s.R01, -0.368133627116, 1.274961364814, -1.925199192581, { 10123455.3, 15234567.4, 18345679.1 } },
      { s.R02, -0.010596555126, qQNaN(), qQNaN(), { -12000499.8, 8000249.7, 20000750.1 } },
   };
}

void expectResiduals(const QVector<ResidualError>& res, const std::vector<Expected>& expected) {
   ASSERT_EQ(res.size(), static_cast<qsizetype> (expected.size()));

   for (int i = 0; i < res.size(); ++i) {
      const auto& e = expected[static_cast<std::size_t> (i)];
      const auto& r = res[i];
      SCOPED_TRACE(e.sat.toString().toStdString());

      EXPECT_TRUE(r.satellite == e.sat);
      EXPECT_NEAR(r.deltaSp3, e.deltaSp3, 1e-6);

      if (std::isnan(e.deltaSdcm)) {
         EXPECT_TRUE(std::isnan(r.deltaSdcm));
         EXPECT_TRUE(std::isnan(r.residual));
      } else {
         EXPECT_NEAR(r.deltaSdcm, e.deltaSdcm, 1e-6);
         EXPECT_NEAR(r.residual,  e.residual,  1e-6);
      }

      EXPECT_NEAR(r.satEcef.x, e.satEcef.x, 1e-6);
      EXPECT_NEAR(r.satEcef.y, e.satEcef.y, 1e-6);
      EXPECT_NEAR(r.satEcef.z, e.satEcef.z, 1e-6);
   }
}
} // namespace

// Без модели антенн (ЦМ = ФЦА): G02 без NAV пропущен, остальные — по контрольным значениям
TEST(ErrorCalculator_Residuals, OneEpochGpsGlonassSbasModes) {
   const Scenario             s;
   io::DataManager            dm(io::DataManager::Config{});
   pipeline::Context          ctx;
   navsolver::ErrorCalculator ec;

   fillInputs(s, dm, ctx);
   ec.computeResidualErrors(ctx);

   expectResiduals(ctx.residualErrors.value(s.t).value(s.p), expectedRows(s));
}

// С моделью антенн: синтетический ANTEX с нулевым PCO (tests/data/antex/zero_pco.atx) — ФЦА совпадает с ЦМ — и
// метаданные PRN → SVN для G01, G03, R01. У R02 метаданных нет: SVN_NOT_RESOLVED, строка [EC][CM2PC_FAIL], НКА
// пропускается; у остальных — те же контрольные значения, что без модели. [ТП]: формат ANTEX — по разбору
// inavFramework (Antex/reader.cpp) и образцу IGS_20.atx, спецификации в docs/ нет
TEST(ErrorCalculator_Residuals, AntennaModelZeroPcoSkipsUnresolvedSvn) {
   const Scenario             s;
   io::DataManager            dm(io::DataManager::Config{});
   pipeline::Context          ctx;
   navsolver::ErrorCalculator ec;

   fillInputs(s, dm, ctx);

   satmeta::SATELLITE_METADATA_FILE meta;
   const auto addSvn = [&meta](const Satellite& sat, const char* svn) {
                          satmeta::SatelliteMetadataRecord r;

                          r.svn    = QString::fromLatin1(svn);
                          r.system = sat.getSystem();
                          r.prn    = sat.getNumber();
                          meta.records.insert(satmeta::SatelliteMetadataReader::makeKey(r.system, r.prn), r);
                          meta.bySvn.insert(r.svn, r);
                       };

   addSvn(s.G01, "G901");
   addSvn(s.G03, "G903");
   addSvn(s.R01, "R901");

   dm.antennaModel_ = std::make_unique<antex::SatelliteAntennaModel>();
   ASSERT_TRUE(dm.antennaModel_->loadAntex(QString::fromUtf8(TEST_DATA_DIR "/antex/zero_pco.atx")));
   ASSERT_TRUE(dm.antennaModel_->loadMetadata(meta));
   ASSERT_TRUE(dm.antennaModel_->isReady());

   ec.computeResidualErrors(ctx);

   auto rows = expectedRows(s);

   rows.pop_back(); // R02 — нет метаданных PRN → SVN, пропущен
   expectResiduals(ctx.residualErrors.value(s.t).value(s.p), rows);
}

// Только LT и RRC = 0: FC сценария заменены — G01 без FC (только LT); G03 — две FC через 0,4 с (интервал в целых
// секундах — 0, не больше порога 0,5 с [ТП] → RRC = 0); R01 — одна FC (предыдущей нет → RRC = 0); R02 — без СДКМ.
// ΔSP3 и координаты — как без замены FC; ΔSDCM и итог — docs/analysis/r7_residuals_expected.py (сценарий R7g),
// формулы — в комментарии к expectedRows
TEST(ErrorCalculator_Residuals, LtOnlyAndZeroRrc) {
   const Scenario             s;
   io::DataManager            dm(io::DataManager::Config{});
   pipeline::Context          ctx;
   navsolver::ErrorCalculator ec;

   fillInputs(s, dm, ctx);

   auto& st = dm.sbasStore_;

   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_1].clear();
   addFast(st, at("10:29:54"), 0, { { 2, -0.40 } });
   addFast(st, at("10:29:54").addMSecs(400), 1, { { 2, -0.43 }, { 3, -0.86 } });
   st.buildCorrectionIndex();

   ec.computeResidualErrors(ctx);

   auto rows = expectedRows(s);

   rows[0].deltaSdcm = -0.154531183092; rows[0].residual = 0.991718295709;  // G01: только LT
   rows[1].deltaSdcm = 0.43;            rows[1].residual = -0.991718295709; // G03: PRC без RRC
   rows[2].deltaSdcm = 1.214961364814;  rows[2].residual = -1.010199192581; // R01: LT и PRC без RRC
   expectResiduals(ctx.residualErrors.value(s.t).value(s.p), rows);
}

// Нет входов — Context без DataManager, нет NAV GPS и ГЛОНАСС, нет SP3: выход до очистки, прежние невязки в
// ctx.residualErrors остаются (характеризация)
TEST(ErrorCalculator_Residuals, NoInputsKeepsResiduals) {
   const Scenario s;
   const auto     expectKept = [&s](const char* what, auto&& removeInput) {
                                  SCOPED_TRACE(what);
                                  io::DataManager            dm(io::DataManager::Config{});
                                  pipeline::Context          ctx;
                                  navsolver::ErrorCalculator ec;
                                  ResidualError              previous;

                                  fillInputs(s, dm, ctx);
                                  removeInput(dm, ctx);
                                  previous.satellite           = s.R01;
                                  ctx.residualErrors[s.t][s.p] = { previous };
                                  ec.computeResidualErrors(ctx);

                                  ASSERT_EQ(ctx.residualErrors.size(), 1);
                                  const auto kept = ctx.residualErrors.value(s.t).value(s.p);

                                  ASSERT_EQ(kept.size(), 1);
                                  EXPECT_TRUE(kept.front().satellite == s.R01);
                               };

   expectKept("нет DataManager", [](io::DataManager&, pipeline::Context& ctx) { ctx.dm = nullptr; });
   expectKept("нет NAV", [](io::DataManager& dm, pipeline::Context&) {
                 dm.rinexGpsFile_.reset();
                 dm.rinexGlonassFile_.reset();
              });
   expectKept("нет SP3", [](io::DataManager& dm, pipeline::Context&) { dm.sp3File_.reset(); });
}

// Пропуски без данных: NAV GPS нет — НКА GPS пропускаются, мастер-часы не применяются (итог R01 = невязка); эпоха 10:15 —
// SP3 есть, NAV нет; 10:45 — SP3 нет; E01 (Galileo) — система вне GPS и ГЛОНАСС; точка p2 в положении R02 по SP3 —
// нулевой LOS, других НКА у неё нет, записи точки нет (llh p2 — только ключ: GRID_POINT упорядочивается по llh).
// Ожидания R01, R02 — docs/analysis/r7_residuals_expected.py (сценарий R7d)
TEST(ErrorCalculator_Residuals, SkipsMissingDataWithoutGps) {
   const Scenario             s;
   io::DataManager            dm(io::DataManager::Config{});
   pipeline::Context          ctx;
   navsolver::ErrorCalculator ec;
   const Satellite            E01{ 1, SatelliteSystem::TYPE::Galileo };
   GRID_POINT                 p2;

   fillInputs(s, dm, ctx);
   dm.rinexGpsFile_.reset();

   auto&                    sp3Recs = dm.sp3File_->records;
   const sp3::SP3_RECORD    r01     = sp3Recs[s.t][s.R01];
   const COORD_XYZ          r02Km   = sp3Recs[s.t][s.R02].coord;

   sp3Recs[s.t][E01]              = sp3Rec(15000.0, -15000.0, 15000.0, 10.0);
   sp3Recs[at("10:15:00")][s.R01] = r01;
   p2.llh.latitude                = 1.0;
   p2.ecef                        = COORD_XYZ(r02Km.x * 1000.0, r02Km.y * 1000.0, r02Km.z * 1000.0); // км → м, как в коде
   ctx.visibleSats[s.t][s.p].append(E01);
   ctx.visibleSats[s.t][p2]             = { s.R02 };
   ctx.visibleSats[at("10:15:00")][s.p] = { s.R01 };
   ctx.visibleSats[at("10:45:00")][s.p] = { s.R01 };

   ec.computeResidualErrors(ctx);

   ASSERT_EQ(ctx.residualErrors.keys(), QList<QDateTime>{ s.t });
   ASSERT_EQ(ctx.residualErrors.value(s.t).size(), 1);
   ASSERT_TRUE(ctx.residualErrors.value(s.t).contains(s.p));

   auto rows = expectedRows(s);

   rows.erase(rows.begin(), rows.begin() + 2); // G01, G03 — нет NAV GPS
   rows[0].residual = -1.643094991930;         // R01: мастер-часы не применяются — итог = невязка
   expectResiduals(ctx.residualErrors.value(s.t).value(s.p), rows);
}
