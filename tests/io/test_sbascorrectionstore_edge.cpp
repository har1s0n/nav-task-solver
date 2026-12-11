#include <gtest/gtest.h>

// Даём тестовый доступ к приватным полям (только в этом TU)
#define private public
#include "modules/IO/sbascorrectionstore.h"
#undef private

#include <inav/SBAS>
#include <QStringList>
#include <QtGlobal>
#include <memory>

using namespace io;
using namespace sbas;

static QDateTime T(const char* s) {
   return QDateTime::fromString(QString::fromUtf8(s), "yyyy-MM-dd hh:mm:ss");
}

template<typename TMsg>
static std::shared_ptr<TMsg> makeMsg(const char* t) {
   auto m = std::make_shared<TMsg>();

   m->recvTime = T(t);
   return m;
}

// Узел ионосферной сетки для тестов выбора клетки: координаты (°), задержка (м), σ²_GIVE (м²); признаки MT26 —
// «Нет мониторинга» (GIVEI = 15) и «Не использовать» (задержка 111111111₂); noMt26 — узел маски без точки MT26
struct IonoNode {
   int    lat;
   int    lon;
   double delay_m;
   double var_m2;
   bool   notMonitored{ false };
   bool   doNotUse{ false };
   bool   noMt26{ false };
};

// MT26 (IODI = 1) с точками 1..N, кроме узлов noMt26: k-я точка — k-й узел списка, порядковые номера «1» маски
// снимка MT18 из loadIonoGrid совпадают с номерами узлов (ИКД СДКМ, 7.9.1)
static std::shared_ptr<MSG_IONOSPHERIC_DELAY_CORRECTIONS> makeMt26(const char*              t,
                                                                   int                      band,
                                                                   const QVector<IonoNode>& nodes) {
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> (t);

   igp26->numberBand = band; igp26->idBand = 0; igp26->iod = 1;

   int k = 1;

   for (const auto& node : nodes) {
      if (!node.noMt26) {
         MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b;
         b.idPoint           = k; b.igp = node.delay_m; b.sigma_give = node.var_m2;
         b.giveiNotMonitored = node.notMonitored; b.delayDoNotUse = node.doNotUse;
         igp26->points.push_back(b);
      }
      ++k;
   }
   return igp26;
}

// Один снимок MT18 (узлы с номерами 1..N подряд, IODI = 1) и одно MT26 в 00:00:30 (makeMt26); затем построение
// индексов стора
static void loadIonoGrid(SBASCorrectionStore& st, int band, const QVector<IonoNode>& nodes) {
   auto igp18 = makeMsg<MSG_IONOSPHERIC_GRID_POINT_MASK> ("2025-01-01 00:00:00");

   igp18->idBand = band; igp18->iod = 1;

   int k = 1;

   for (const auto& node : nodes) {
      MSG_IONOSPHERIC_GRID_POINT_MASK::NODE_GRID n;
      n.idPoint = k; n.lat = node.lat; n.lon = node.lon;
      igp18->coordinatesRange.push_back(n);
      ++k;
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_GRID_POINT_MASK].push_back(igp18);
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(makeMt26("2025-01-01 00:00:30", band, nodes));
   st.buildCorrectionIndex();
}

// Перехват сообщений qDebug на время жизни объекта: строка [STORE][IONO_CELL] — диагностика выбора клетки стором
class DebugCapture {
public:
   DebugCapture() : previous_(qInstallMessageHandler(&DebugCapture::handle)) {
      lines().clear();
   }

   ~DebugCapture() {
      qInstallMessageHandler(previous_);
   }

   DebugCapture(const DebugCapture&)            = delete;
   DebugCapture& operator=(const DebugCapture&) = delete;

   // Первое перехваченное сообщение, которое начинается с tag; пустая строка, если такого нет
   QString first(const QString& tag) const {
      for (const auto& line : lines()) {
         if (line.startsWith(tag)) {
            return line;
         }
      }
      return {};
   }

private:
   static QStringList& lines() {
      static QStringList captured;

      return captured;
   }

   static void handle(QtMsgType, const QMessageLogContext&, const QString& msg) {
      lines().append(msg);
   }

   QtMessageHandler previous_;
};

// ---------- PRN: правая граница исключается ----------
TEST(SBASCorrectionStore_Edge, PRNMaskBoundaryExclusiveRight) {
   SBASCorrectionStore st;

   auto m = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m->activePsps = { 10 };
   MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS;
   m->satelites = { s };
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m);

   st.buildCorrectionIndex();

   // Внутри окна [00:00:00, 00:10:00) — на 00:05:00 доступно
   auto ok_in = st.resolveByLocalIndex(10, T("2025-01-01 00:05:00"));
   ASSERT_TRUE(ok_in.has_value());

   // Ровно по правой границе — НЕ входит
   auto ok_out = st.resolveByLocalIndex(10, T("2025-01-01 00:10:00"));
   ASSERT_FALSE(ok_out.has_value());
}

// ---------- PRN: ремап локального индекса по времени ----------
TEST(SBASCorrectionStore_Edge, PRNMaskRemapLocalIndex) {
   SBASCorrectionStore st;

   // Маска #1: локальный 10 -> GPS PRN=10 в [00:00,00:10)
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m1->satelites = { s }; }
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // Маска #2: локальный 10 -> GPS PRN=11 в [00:10,00:20)
   auto m2 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:10:00");
   m2->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 11; s.systemSat = PURPOSE_SYSTEM::GPS; m2->satelites = { s }; }
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m2);

   st.buildCorrectionIndex();

   auto s1 = st.resolveByLocalIndex(10, T("2025-01-01 00:05:00"));
   ASSERT_TRUE(s1.has_value());
   EXPECT_EQ(s1->getNumber(), 10);

   auto s2 = st.resolveByLocalIndex(10, T("2025-01-01 00:15:00"));
   ASSERT_TRUE(s2.has_value());
   EXPECT_EQ(s2->getNumber(), 11);
}

// ---------- UDRE: doNotUse -> игнорируется ----------
TEST(SBASCorrectionStore_Edge, UDRE_DoNotUse_Ignored) {
   SBASCorrectionStore st;

   // PRN (локальный 10 -> GPS:10, 11 -> GPS:11 — контрольный)
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10, 11 };
   { MSG_PRN_MASK::Satelite_PRN s10; s10.satId = 10; s10.systemSat = PURPOSE_SYSTEM::GPS;
     MSG_PRN_MASK::Satelite_PRN s11; s11.satId = 11; s11.systemSat = PURPOSE_SYSTEM::GPS;
     m1->satelites = { s10, s11 }; }
   m1->iodp = 2; // = IODP сообщений (ИКД СДКМ, Г.6.2.2)
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // FAST Type2: запись с doNotUse=true и контрольная без него
   // satNum — порядковый номер НКА в маске (ИКД СДКМ, §7.2), а не номер ПСП
   auto f2 = makeMsg<MSG_FAST_CORRECTIONS> ("2025-01-01 00:00:10");
   f2->iodf = 1; f2->iodp = 2;
   MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION sat{};
   sat.satNum       = 1;
   sat.UDREI        = 4;
   sat.UDREI_meters = 4.0;
   sat.sigma_UDREI  = 1.0;
   sat.doNotUse     = true;
   MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION ctl = sat;
   ctl.satNum       = 2;
   ctl.doNotUse     = false;
   f2->satelites    = { sat, ctl };
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_2].push_back(f2);

   st.buildCorrectionIndex();

   // Запрос через 10 с после MT2: UDREI действует 18 с (ИКД СДКМ, табл. Г.2)
   // Контрольный НКА без doNotUse даёт оценку: данные приняты стором
   Satellite c(11, SatelliteSystem::TYPE::GPS);
   ASSERT_TRUE(st.udreSigma_m2(c, T("2025-01-01 00:00:20")).has_value());

   Satellite s(10, SatelliteSystem::TYPE::GPS);
   auto base = st.udreSigma_m2(s, T("2025-01-01 00:00:20"));
   // Ожидаем, что doNotUse ведёт к отсутствию валидной оценки
   EXPECT_FALSE(base.has_value());
}

// ---------- INTEGRITY only: нет FAST -> var_eff == var_base ----------
TEST(SBASCorrectionStore_Edge, IntegrityOnly_BaseEqualsEff) {
   SBASCorrectionStore st;

   // PRN
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m1->satelites = { s }; }
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // INTEGRITY Type 6: UDRE без FAST
   // satNum — порядковый номер НКА в маске (ИКД СДКМ, §7.2), а не номер ПСП
   auto t6 = makeMsg<MSG_INTEGRITY_INFORMATION> ("2025-01-01 00:00:05");
   t6->iodfi = { 0, 0, 0, 0 };
   MSG_INTEGRITY_INFORMATION::Satelite_PRN_UDREI u{};
   u.satNum      = 1; u.UDREI = 3; u.UDREI_meters = 3.0; u.sigma_UDREI = 0.75; u.doNotUse = false;
   t6->satelites = { u };
   st.parsed_[MESSAGE_TYPE::INTEGRITY_INFORMATION].push_back(t6);

   st.buildCorrectionIndex();

   Satellite s(10, SatelliteSystem::TYPE::GPS);
   // Запрос через 10 с после MT6: UDREI действует 18 с (ИКД СДКМ, табл. Г.2)
   auto base = st.udreSigma_m2(s, T("2025-01-01 00:00:15"));
   auto eff  = st.udreSigmaEff_m2(s, T("2025-01-01 00:00:15"));
   ASSERT_TRUE(base.has_value());
   ASSERT_TRUE(eff.has_value());
   EXPECT_NEAR(*base, *eff, 1e-12);
}

// ---------- DEG: a=0 -> var_eff == var_base (даже при наличии FAST) ----------
TEST(SBASCorrectionStore_Edge, DegradationZero_NoGrowth) {
   SBASCorrectionStore st;

   // PRN
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m1->satelites = { s }; }
   m1->iodp = 2; // = IODP сообщений (ИКД СДКМ, Г.6.2.2)
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // FAST (обновление в 00:00:10)
   // satNum — порядковый номер НКА в маске (ИКД СДКМ, §7.2), а не номер ПСП
   auto f2 = makeMsg<MSG_FAST_CORRECTIONS> ("2025-01-01 00:00:10");
   f2->iodf = 1; f2->iodp = 2;
   MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION sat{};
   sat.satNum    = 1; sat.UDREI = 4; sat.UDREI_meters = 4.0; sat.sigma_UDREI = 1.0; sat.doNotUse = false;
   f2->satelites = { sat };
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_2].push_back(f2);

   // DEG: a=0
   auto d7 = makeMsg<MSG_FAST_CORRECTION_DEGRADATION_FACTOR> ("2025-01-01 00:00:15");
   d7->iodp = 2;
   MSG_FAST_CORRECTION_DEGRADATION_FACTOR::Satelite_PRN_FCD d{};
   d.satNum      = 1; d.a = 0.0; d.updateInterval = 120; d.doNotUse = false;
   d7->satelites = { d };
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTION_DEGRADATION_FACTOR].push_back(d7);

   st.buildCorrectionIndex();

   Satellite s(10, SatelliteSystem::TYPE::GPS);
   // Запрос через 10 с после MT2: UDREI действует 18 с (ИКД СДКМ, табл. Г.2)
   auto base = st.udreSigma_m2(s,  T("2025-01-01 00:00:20"));
   auto eff  = st.udreSigmaEff_m2(s, T("2025-01-01 00:00:20"));
   ASSERT_TRUE(base.has_value());
   ASSERT_TRUE(eff.has_value());
   EXPECT_NEAR(*base, *eff, 1e-12);
}

// ---------- IONO: IODI mismatch -> отказ ----------
TEST(SBASCorrectionStore_Edge, Iono_IODI_Mismatch_Fails) {
   SBASCorrectionStore st;

   // Type 18: band=0, IODI=1, один узел
   auto igp18 = makeMsg<MSG_IONOSPHERIC_GRID_POINT_MASK> ("2025-01-01 00:00:00");

   igp18->idBand = 0; igp18->iod = 1;
   { MSG_IONOSPHERIC_GRID_POINT_MASK::NODE_GRID n; n.idPoint = 1; n.lat = 10; n.lon = 20; igp18->coordinatesRange.push_back(n); }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_GRID_POINT_MASK].push_back(igp18);

   // Type 26: тот же узел, но IODI=2
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> ("2025-01-01 00:00:30");
   igp26->numberBand = 0; igp26->iod = 2;
   { MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b; b.idPoint = 1; b.igp = 5.0; b.sigma_give = 0.25;
     igp26->points.push_back(b); }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(igp26);

   st.buildCorrectionIndex();

   double vd = 0.0, var = 0.0;
   bool   ok = st.ionoVerticalAt(qDegreesToRadians(10.0), qDegreesToRadians(20.0),
                                 T("2025-01-01 00:01:00"), vd, var);
   EXPECT_FALSE(ok);
}

// ---------- IONO: IPP точно в узле -> вернуть значение узла ----------
TEST(SBASCorrectionStore_Edge, Iono_OnNode_ReturnsNodeValue) {
   SBASCorrectionStore st;

   // 18: клетка 5×5° из 4-х узлов (IODI=1; ИКД СДКМ, И.3.2.1)
   auto igp18 = makeMsg<MSG_IONOSPHERIC_GRID_POINT_MASK> ("2025-01-01 00:00:00");

   igp18->idBand = 0; igp18->iod = 1;
   {
      MSG_IONOSPHERIC_GRID_POINT_MASK::NODE_GRID n;
      n.idPoint = 1; n.lat = 10; n.lon = 20; igp18->coordinatesRange.push_back(n);
      n.idPoint = 2; n.lat = 10; n.lon = 25; igp18->coordinatesRange.push_back(n);
      n.idPoint = 3; n.lat = 15; n.lon = 20; igp18->coordinatesRange.push_back(n);
      n.idPoint = 4; n.lat = 15; n.lon = 25; igp18->coordinatesRange.push_back(n);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_GRID_POINT_MASK].push_back(igp18);

   // 26: значения, узел (10,20) = 7.0 м
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> ("2025-01-01 00:00:30");
   igp26->numberBand = 0; igp26->iod = 1;
   {
      MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b;
      b.sigma_give = 0.25;
      b.idPoint    = 1; b.igp = 7.0; igp26->points.push_back(b);
      b.idPoint    = 2; b.igp = 4.0; igp26->points.push_back(b);
      b.idPoint    = 3; b.igp = 6.0; igp26->points.push_back(b);
      b.idPoint    = 4; b.igp = 8.0; igp26->points.push_back(b);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(igp26);

   st.buildCorrectionIndex();

   double vd = 0.0, var = 0.0;
   bool   ok = st.ionoVerticalAt(qDegreesToRadians(10.0), qDegreesToRadians(20.0),
                                 T("2025-01-01 00:01:00"), vd, var);
   ASSERT_TRUE(ok);
   EXPECT_NEAR(vd, 7.0, 1e-12);
}

// ---------- IONO: в маске три узла клетки -> 3-точечная интерполяция (ИКД СДКМ, И.3.2.1, шаг 2) ----------
TEST(SBASCorrectionStore_Edge, Iono_MissingNode_ThreePointInterp) {
   SBASCorrectionStore st;

   // 18: три узла клетки 5×5° (нет 4-го — 15N 25E)
   auto igp18 = makeMsg<MSG_IONOSPHERIC_GRID_POINT_MASK> ("2025-01-01 00:00:00");

   igp18->idBand = 0; igp18->iod = 1;
   {
      MSG_IONOSPHERIC_GRID_POINT_MASK::NODE_GRID n;
      n.idPoint = 1; n.lat = 10; n.lon = 20; igp18->coordinatesRange.push_back(n);
      n.idPoint = 2; n.lat = 10; n.lon = 25; igp18->coordinatesRange.push_back(n);
      n.idPoint = 3; n.lat = 15; n.lon = 20; igp18->coordinatesRange.push_back(n);
      // n.idPoint=4 отсутствует
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_GRID_POINT_MASK].push_back(igp18);

   // 26: значения для имеющихся узлов
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> ("2025-01-01 00:00:30");
   igp26->numberBand = 0; igp26->iod = 1;
   {
      MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b;
      b.sigma_give = 0.25;
      b.idPoint    = 1; b.igp = 2.0; igp26->points.push_back(b);
      b.idPoint    = 2; b.igp = 4.0; igp26->points.push_back(b);
      b.idPoint    = 3; b.igp = 6.0; igp26->points.push_back(b);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(igp26);

   st.buildCorrectionIndex();

   double vd = 0.0, var = 0.0;
   bool   ok = st.ionoVerticalAt(qDegreesToRadians(12.5), qDegreesToRadians(22.5),
                                 T("2025-01-01 00:01:00"), vd, var);
   ASSERT_TRUE(ok);
   // (И.18): W1 = ypp = 0.5, W2 = 1 − xpp − ypp = 0, W3 = xpp = 0.5 → τ = 0.5·6 + 0·2 + 0.5·4 = 5 м
   EXPECT_NEAR(vd,  5.0,   1e-12);
   // σ²_UIVE = Σ Wn·σ²n,ionogrid (И.36) = 0.5·0.25 + 0·0.25 + 0.5·0.25 = 0.25 м²
   EXPECT_NEAR(var, 0.25,  1e-12);
}

// ---------- IONO: у выбранного узла «Не использовать» — поправки нет (ИКД СДКМ, И.3.2.1, с. 133; И.3.3.1) ----------
TEST(SBASCorrectionStore_Edge, Iono_DelayDoNotUse_NoCorrection) {
   SBASCorrectionStore st;

   // 18: четыре узла клетки 40N–45N × 60E–65E; номера узлов подряд с 1, поэтому порядковый номер точки MT26
   // совпадает с номером узла
   auto igp18 = makeMsg<MSG_IONOSPHERIC_GRID_POINT_MASK> ("2025-01-01 00:00:00");

   igp18->idBand = 6; igp18->iod = 1;
   {
      MSG_IONOSPHERIC_GRID_POINT_MASK::NODE_GRID n;
      n.idPoint = 1; n.lat = 40; n.lon = 60; igp18->coordinatesRange.push_back(n);
      n.idPoint = 2; n.lat = 45; n.lon = 60; igp18->coordinatesRange.push_back(n);
      n.idPoint = 3; n.lat = 40; n.lon = 65; igp18->coordinatesRange.push_back(n);
      n.idPoint = 4; n.lat = 45; n.lon = 65; igp18->coordinatesRange.push_back(n);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_GRID_POINT_MASK].push_back(igp18);

   // 26: у узла 4 задержка 111111111₂ = 63,875 м — «Не использовать» (ИКД СДКМ, И.3.2.1, И.3.3.1)
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> ("2025-01-01 00:00:30");
   igp26->numberBand = 6; igp26->idBand = 0; igp26->iod = 1;
   {
      MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b;
      b.idPoint = 1; b.igp = 1.0; b.sigma_give = 0.1; igp26->points.push_back(b);
      b.idPoint = 2; b.igp = 1.0; b.sigma_give = 0.2; igp26->points.push_back(b);
      b.idPoint = 3; b.igp = 1.0; b.sigma_give = 0.3; igp26->points.push_back(b);
      b.idPoint = 4; b.igp = 63.875; b.sigma_give = 1.0; b.delayDoNotUse = true; igp26->points.push_back(b);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(igp26);

   st.buildCorrectionIndex();

   // Выбрана клетка 40–45N × 60–65E — все четыре узла в маске (И.3.2.1, шаг 1); у узла 4 «Не использовать» —
   // ионосферная коррекция недоступна, хотя IPP 41N 61E внутри треугольника трёх остальных
   double vd = 0.0, var = 0.0;
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(41.0), qDegreesToRadians(61.0),
                                  T("2025-01-01 00:01:00"), vd, var));
}

// ---------- IONO: точка MT26 — порядковый номер «1» в IGP Mask, а не номер разряда (ИКД СДКМ, 7.9.1, Б.2.1.1) ----------
TEST(SBASCorrectionStore_Edge, Iono_Mt26OrdinalMapsToMaskBit) {
   SBASCorrectionStore st;

   // 18: диапазон 6, в маске разряды 22, 23, 47, 48 — 40N 60E, 45N 60E, 40N 65E, 45N 65E (ИКД СДКМ, табл. 22)
   auto igp18 = makeMsg<MSG_IONOSPHERIC_GRID_POINT_MASK> ("2025-01-01 00:00:00");

   igp18->idBand = 6; igp18->iod = 1;
   {
      MSG_IONOSPHERIC_GRID_POINT_MASK::NODE_GRID n;
      n.idPoint = 22; n.lat = 40; n.lon = 60; igp18->coordinatesRange.push_back(n);
      n.idPoint = 23; n.lat = 45; n.lon = 60; igp18->coordinatesRange.push_back(n);
      n.idPoint = 47; n.lat = 40; n.lon = 65; igp18->coordinatesRange.push_back(n);
      n.idPoint = 48; n.lat = 45; n.lon = 65; igp18->coordinatesRange.push_back(n);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_GRID_POINT_MASK].push_back(igp18);

   // 26: блок 0; точки 1–4 — порядковые номера «1» маски, то есть разряды 22, 23, 47, 48;
   // точка 5 — ячейка сверх числа узлов маски, ни к одному узлу не относится
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> ("2025-01-01 00:00:30");
   igp26->numberBand = 6; igp26->idBand = 0; igp26->iod = 1;
   {
      MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b;
      b.idPoint = 1; b.igp = 1.0; b.sigma_give = 0.1; igp26->points.push_back(b);
      b.idPoint = 2; b.igp = 1.0; b.sigma_give = 0.2; igp26->points.push_back(b);
      b.idPoint = 3; b.igp = 1.0; b.sigma_give = 0.3; igp26->points.push_back(b);
      b.idPoint = 4; b.igp = 1.0; b.sigma_give = 1.0; igp26->points.push_back(b);
      b.idPoint = 5; b.igp = 1.0; b.sigma_give = 9.9; igp26->points.push_back(b);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(igp26);

   st.buildCorrectionIndex();

   double vd = 0.0, var = 0.0;
   bool   ok = st.ionoVerticalAt(qDegreesToRadians(41.0), qDegreesToRadians(61.0),
                                 T("2025-01-01 00:01:00"), vd, var);
   ASSERT_TRUE(ok);
   // По четырём узлам (И.15), IPP 41N 61E: xpp = ypp = 0,2 → W(40N 60E) = 0,64, W(40N 65E) = 0,16,
   // W(45N 60E) = 0,16, W(45N 65E) = 0,04; σ²_UIVE (И.36) = 0,64·0,1 + 0,16·0,3 + 0,16·0,2 + 0,04·1,0 =
   // 0,184 м² (вручную)
   EXPECT_NEAR(var, 0.184, 1e-12);
}

// ---------- IONO: IPP на 60–75° — клетка 5° по широте × 10° по долготе, а не трапеция (ИКД СДКМ, И.3.2.1) ----------
TEST(SBASCorrectionStore_Edge, Iono_Cell5x10_AboveLat60) {
   SBASCorrectionStore st;

   // Ряд 60N — через 5° (40, 45, 50E), ряд 65N — через 10° (40, 50E); у лишнего узла 60N 45E задержка 100 м
   loadIonoGrid(st, 9, { { 60, 40, 1.0, 0.1 }, { 60, 45, 100.0, 9.0 }, { 60, 50, 2.0, 0.2 },
                         { 65, 40, 3.0, 0.3 }, { 65, 50, 4.0, 0.4 } });

   double     vd = 0.0, var = 0.0;
   const bool ok = st.ionoVerticalAt(qDegreesToRadians(63.0), qDegreesToRadians(47.0),
                                     T("2025-01-01 00:01:00"), vd, var);
   ASSERT_TRUE(ok);
   // Клетка 60–65N × 40–50E: xpp = 0,7, ypp = 0,6 (И.16); W1(65N 50E) = 0,42, W2(65N 40E) = 0,18,
   // W3(60N 40E) = 0,12, W4(60N 50E) = 0,28 (И.15); τ = 2,90 м, σ²_UIVE (И.36) = 0,29 м² (вручную, Decimal)
   EXPECT_NEAR(vd,  2.90, 1e-12);
   EXPECT_NEAR(var, 0.29, 1e-12);
}

// ---------- IONO: три узла клетки, но IPP вне их треугольника — поправки нет (ИКД СДКМ, И.3.2.1, шаги 2, 5) ----------
TEST(SBASCorrectionStore_Edge, Iono_TriangleWithoutIpp_NoCorrection) {
   SBASCorrectionStore st;

   // Клетка 10–15N × 20–25E без узла 15N 25E; IPP (14N, 24E): xpp + ypp = 0,8 + 0,8 > 1 — вне треугольника
   loadIonoGrid(st, 0, { { 10, 20, 2.0, 0.25 }, { 10, 25, 4.0, 0.25 }, { 15, 20, 6.0, 0.25 } });

   double vd = 0.0, var = 0.0;
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(14.0), qDegreesToRadians(24.0),
                                  T("2025-01-01 00:01:00"), vd, var));
}

// ---------- IONO: клетки 5×5° нет — клетка 10×10° с ближайшим к IPP центром (И.3.2.1, шаг 3; [ТП] 2026-11-23) ----------
TEST(SBASCorrectionStore_Edge, Iono_Cell10x10_NearestCenter) {
   SBASCorrectionStore st;

   // Полные клетки A 5–15N × 15–25E (центр 10N 20E) и B 10–20N × 20–30E (центр 15N 25E); у клетки 5×5°
   // 10–15N × 20–25E вокруг IPP (12N, 22E) только два узла
   loadIonoGrid(st, 0, { { 5, 15, 1.0, 0.1 }, { 5, 25, 2.0, 0.2 }, { 15, 15, 3.0, 0.3 }, { 15, 25, 4.0, 0.4 },
                         { 10, 20, 10.0, 5.0 }, { 10, 30, 20.0, 5.0 }, { 20, 20, 30.0, 5.0 }, { 20, 30, 40.0, 5.0 } });

   double     vd = 0.0, var = 0.0;
   const bool ok = st.ionoVerticalAt(qDegreesToRadians(12.0), qDegreesToRadians(22.0),
                                     T("2025-01-01 00:01:00"), vd, var);
   ASSERT_TRUE(ok);
   // Центр A ближе (2,83° против 4,24°); xpp = ypp = 0,7 → W1 = 0,49, W2 = W4 = 0,21, W3 = 0,09 (И.15, И.16);
   // τ = 3,10 м, σ²_UIVE = 0,31 м² (вручную, Decimal)
   EXPECT_NEAR(vd,  3.10, 1e-12);
   EXPECT_NEAR(var, 0.31, 1e-12);
}

// ---------- IONO: IPP восточнее маски — поправки нет, без экстраполяции (ИКД СДКМ, И.3.2.1, шаг 5) ----------
TEST(SBASCorrectionStore_Edge, Iono_IppBeyondMask_NoCorrection) {
   SBASCorrectionStore st;

   loadIonoGrid(st, 0, { { 10, 20, 2.0, 0.25 }, { 10, 25, 4.0, 0.25 }, { 15, 20, 6.0, 0.25 }, { 15, 25, 8.0, 0.25 } });

   double vd = 0.0, var = 0.0;
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(12.0), qDegreesToRadians(27.0),
                                  T("2025-01-01 00:01:00"), vd, var));
}

// ---------- IONO: IPP севернее 75° — поправки нет до отдельного среза ([ТП], решение 2026-11-23) ----------
TEST(SBASCorrectionStore_Edge, Iono_IppAbove75_NoCorrection) {
   SBASCorrectionStore st;

   loadIonoGrid(st, 9, { { 75, 0, 2.0, 0.25 }, { 75, 10, 4.0, 0.25 }, { 80, 0, 6.0, 0.25 }, { 80, 10, 8.0, 0.25 } });

   double vd = 0.0, var = 0.0;
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(76.0), qDegreesToRadians(5.0),
                                  T("2025-01-01 00:01:00"), vd, var));
}

// Клетка 40–45N × 60–65E с узлом 45N 65E (corner) и полная клетка 40–50N × 60–70E вокруг IPP 44N 64E. Контроль
// для IPP 41N 61E (И.18): xpp = ypp = 0,2 → W1(45N 60E) = 0,2, W2(40N 60E) = 0,6, W3(40N 65E) = 0,2; τ = 1,60 м,
// σ²_UIVE (И.36) = 0,46 м² (вручную, Decimal). С узлом 45N 65E по (И.15) вышло бы 3,44 м и 0,792 м²
static QVector<IonoNode> gridWithCorner(const IonoNode& corner) {
   return { { 40, 60, 1.0, 0.4 }, { 40, 65, 2.0, 0.5 }, { 45, 60, 3.0, 0.6 }, corner,
            { 40, 70, 20.0, 5.0 }, { 50, 60, 30.0, 5.0 }, { 50, 70, 40.0, 5.0 } };
}

static void loadGridWithCorner(SBASCorrectionStore& st, const IonoNode& corner) {
   loadIonoGrid(st, 6, gridWithCorner(corner));
}

// ---------- IONO: «Нет мониторинга» у одного из четырёх выбранных — 3-точечная интерполяция, только если IPP внутри
// треугольника трёх остальных; к клетке 10×10° выбор не переходит (ИКД СДКМ, И.3.2.1, с. 133; И.3.3.1) ----------
TEST(SBASCorrectionStore_Edge, Iono_NotMonitored_ThreePointOnlyInTriangle) {
   SBASCorrectionStore st;
   IonoNode            corner{ 45, 65, 50.0, 9.0 };

   corner.notMonitored = true;
   loadGridWithCorner(st, corner);

   double vd = 0.0, var = 0.0;
   ASSERT_TRUE(st.ionoVerticalAt(qDegreesToRadians(41.0), qDegreesToRadians(61.0),
                                 T("2025-01-01 00:01:00"), vd, var));
   EXPECT_NEAR(vd,  1.60, 1e-12);
   EXPECT_NEAR(var, 0.46, 1e-12);

   // IPP 44N 64E: xpp + ypp = 1,6 > 1 — вне треугольника, поправки нет
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(44.0), qDegreesToRadians(64.0),
                                  T("2025-01-01 00:01:00"), vd, var));
}

// ---------- IONO: узел маски без действующей записи MT26 — как «Нет мониторинга» ([ТП], решение 2026-11-23) ----------
TEST(SBASCorrectionStore_Edge, Iono_MaskNodeWithoutMt26_AsNotMonitored) {
   SBASCorrectionStore st;
   IonoNode            corner{ 45, 65, 50.0, 9.0 };

   corner.noMt26 = true;
   loadGridWithCorner(st, corner);

   double vd = 0.0, var = 0.0;
   ASSERT_TRUE(st.ionoVerticalAt(qDegreesToRadians(41.0), qDegreesToRadians(61.0),
                                 T("2025-01-01 00:01:00"), vd, var));
   EXPECT_NEAR(vd,  1.60, 1e-12);
   EXPECT_NEAR(var, 0.46, 1e-12);

   // IPP 44N 64E — вне треугольника, поправки нет
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(44.0), qDegreesToRadians(64.0),
                                  T("2025-01-01 00:01:00"), vd, var));
}

// ---------- IONO: три узла клетки без ЮЗ, ЮВ или СЗ — 3-точечная интерполяция, если IPP внутри их треугольника, иначе
// поправки нет (ИКД СДКМ, И.3.2.1, шаги 2, 5; И.3.3.1, рис. И.4) ----------
TEST(SBASCorrectionStore_Edge, Iono_TriangleOrientations) {
   // Клетка 10–15N × 20–25E; IPP внутри — x = 0,2, y = 0,4 от вершины прямого угла (И.16, И.18); τ и σ²_UIVE (И.36) —
   // docs/analysis/r8_iono_expected.py (сценарий TRI, Decimal), без кода стора
   const IonoNode sw{ 10, 20, 1.0, 0.1 }, se{ 10, 25, 2.0, 0.2 }, nw{ 15, 20, 4.0, 0.4 }, ne{ 15, 25, 8.0, 0.8 };

   struct Case {
      const char*       name;
      QVector<IonoNode> nodes;
      double            inLat, inLon, delay_m, var_m2, outLat, outLon;
   };

   const Case cases[] = {
      { "без ЮЗ", { se, nw, ne }, 13.0, 24.0, 4.8, 0.48, 11.0, 21.0 },
      { "без ЮВ", { sw, nw, ne }, 13.0, 21.0, 3.6, 0.36, 11.0, 24.0 },
      { "без СЗ", { sw, se, ne }, 12.0, 24.0, 4.2, 0.42, 14.0, 21.0 }
   };

   for (const auto& c : cases) {
      SCOPED_TRACE(c.name);
      SBASCorrectionStore st;

      loadIonoGrid(st, 0, c.nodes);

      double vd = 0.0, var = 0.0;
      ASSERT_TRUE(st.ionoVerticalAt(qDegreesToRadians(c.inLat), qDegreesToRadians(c.inLon),
                                    T("2025-01-01 00:01:00"), vd, var));
      EXPECT_NEAR(vd,  c.delay_m, 1e-12);
      EXPECT_NEAR(var, c.var_m2,  1e-12);
      EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(c.outLat), qDegreesToRadians(c.outLon),
                                     T("2025-01-01 00:01:00"), vd, var));
   }
}

// ---------- IONO: клетки на равном удалении от IPP при одной широте — первой берётся западная (ИКД СДКМ, И.3.2.1;
// порядок при равенстве — [ТП], решение 2026-11-23) ----------
TEST(SBASCorrectionStore_Edge, Iono_EqualDistanceCells_SmallerLonFirst) {
   // Полные клетки 10–15N × 40–45E и 45–50E; IPP (12N, 45E) на общем меридиане — центры удалены одинаково
   // (45° переводится в радианы и обратно без округления); «Не использовать» у узла выбранной клетки — поправки
   // нет (И.3.3.1)
   const auto gridWithDoNotUse = [](int dnuLon) {
      QVector<IonoNode> nodes = { { 10, 40, 1.0, 0.1 }, { 10, 45, 2.0, 0.2 }, { 10, 50, 4.0, 0.4 },
                                  { 15, 40, 3.0, 0.3 }, { 15, 45, 7.0, 0.7 }, { 15, 50, 5.0, 0.5 } };

      for (auto& n : nodes) {
         n.doNotUse = (n.lat == 10) && (n.lon == dnuLon);
      }
      return nodes;
   };
   const double ippLat = qDegreesToRadians(12.0);
   const double ippLon = qDegreesToRadians(45.0);
   double       vd     = 0.0, var = 0.0;

   // «Не использовать» у узла 10N 40E западной клетки — поправки нет, хотя восточная клетка годна
   SBASCorrectionStore west;

   loadIonoGrid(west, 0, gridWithDoNotUse(40));
   EXPECT_FALSE(west.ionoVerticalAt(ippLat, ippLon, T("2025-01-01 00:01:00"), vd, var));

   // «Не использовать» у узла 10N 50E восточной клетки — поправка по западной: x = 1, y = 0,4 (И.16);
   // W1(15N 45E) = 0,4, W4(10N 45E) = 0,6 (И.15); τ = 4,0 м, σ²_UIVE (И.36) = 0,40 м² — r8_iono_expected.py
   // (сценарий EQD, Decimal)
   SBASCorrectionStore east;

   loadIonoGrid(east, 0, gridWithDoNotUse(50));
   ASSERT_TRUE(east.ionoVerticalAt(ippLat, ippLon, T("2025-01-01 00:01:00"), vd, var));
   EXPECT_NEAR(vd,  4.0,  1e-12);
   EXPECT_NEAR(var, 0.40, 1e-12);
}

// ---------- IONO: у узла маски последняя запись MT26 истекла — как «Нет мониторинга» ([ТП], решение 2026-11-23);
// статус EXP — в строке [STORE][IONO_CELL] ----------
TEST(SBASCorrectionStore_Edge, Iono_ExpiredCorner_AsNotMonitored) {
   SBASCorrectionStore st;
   IonoNode            corner{ 45, 65, 50.0, 9.0 };

   loadGridWithCorner(st, corner);

   // Второе MT26 в 00:12:00 — без узла 45N 65E: его запись от 00:00:30 действует 600 с (ИКД СДКМ, табл. Г.2) и в
   // 00:13:00 истекла; снимок маски действует до 00:22:00 (последнее сообщение + 600 с)
   corner.noMt26 = true;
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(
      makeMt26("2025-01-01 00:12:00", 6, gridWithCorner(corner)));
   st.buildCorrectionIndex();

   // IPP 41N 61E — 3-точечная интерполяция по трём остальным узлам клетки: τ = 1,60 м, σ²_UIVE (И.36) = 0,46 м² —
   // docs/analysis/r8_iono_expected.py (сценарий EXP, Decimal)
   double vd = 0.0, var = 0.0;
   {
      DebugCapture log;

      ASSERT_TRUE(st.ionoVerticalAt(qDegreesToRadians(41.0), qDegreesToRadians(61.0),
                                    T("2025-01-01 00:13:00"), vd, var));

      const QString line = log.first("[STORE][IONO_CELL]");
      EXPECT_TRUE(line.contains("c4=(45.0,65.0,EXP)")) << line.toStdString();
   }
   EXPECT_NEAR(vd,  1.60, 1e-12);
   EXPECT_NEAR(var, 0.46, 1e-12);

   // IPP 44N 64E — вне треугольника, поправки нет; к клетке 10×10° выбор не переходит
   EXPECT_FALSE(st.ionoVerticalAt(qDegreesToRadians(44.0), qDegreesToRadians(64.0),
                                  T("2025-01-01 00:13:00"), vd, var));
}

// ---------- IONO: клетка через 180° — x по И.16 с учётом разрыва долготы; долготы углов в строке [STORE][IONO_CELL] —
// в [−180°, 180°) ----------
TEST(SBASCorrectionStore_Edge, Iono_Antimeridian_Cell5x10) {
   SBASCorrectionStore st;

   loadIonoGrid(st, 0, { { 60, 175, 1.0, 0.1 }, { 60, -175, 2.0, 0.2 },
                         { 65, 175, 4.0, 0.4 }, { 65, -175, 8.0, 0.8 } });

   // IPP (62N, 178W): клетка 5° × 10° — 60–65N × 175E–175W (И.3.2.1); x = 0,7, y = 0,4 (И.16); τ = 3,74 м,
   // σ²_UIVE (И.36) = 0,374 м² — docs/analysis/r8_iono_expected.py (сценарий AM, Decimal)
   double       vd = 0.0, var = 0.0;
   DebugCapture log;

   ASSERT_TRUE(st.ionoVerticalAt(qDegreesToRadians(62.0), qDegreesToRadians(-178.0),
                                 T("2025-01-01 00:01:00"), vd, var));
   EXPECT_NEAR(vd,  3.74,  1e-12);
   EXPECT_NEAR(var, 0.374, 1e-12);

   const QString line = log.first("[STORE][IONO_CELL]");
   EXPECT_TRUE(line.contains("c1=(60.0,175.0,OK) c2=(60.0,-175.0,OK) c3=(65.0,175.0,OK) c4=(65.0,-175.0,OK) cell=5x10"))
      << line.toStdString();
}

// ---------- LongTerm: выбор по смене FAST IODP ----------
TEST(SBASCorrectionStore_Edge, LongTerm_SelectByFastIodpChange) {
   SBASCorrectionStore st;

   // PRN
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m1->satelites = { s }; }
   m1->iodp = 1; // IODP маски; LT используется только при совпадении (ИКД СДКМ, Г.6.2.2)
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // Смена IODP — новая маска MT1 с тем же составом и IODP 2
   auto m2 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:05:00");

   m2->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m2->satelites = { s }; }
   m2->iodp = 2;
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m2);

   // Два FAST с разными iodp
   // satNum и prn — порядковый номер НКА в маске (ИКД СДКМ, §7.2), а не номер ПСП
   auto fA = makeMsg<MSG_FAST_CORRECTIONS> ("2025-01-01 00:00:10");
   fA->iodf = 1; fA->iodp = 1;
   { MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION a{}; a.satNum = 1; a.UDREI = 2; a.UDREI_meters = 2; a.sigma_UDREI = 0.5;
     a.doNotUse = false; fA->satelites = { a }; }
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_2].push_back(fA);

   auto fB = makeMsg<MSG_FAST_CORRECTIONS> ("2025-01-01 00:05:00");
   fB->iodf = 1; fB->iodp = 2;
   { MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION a{}; a.satNum = 1; a.UDREI = 2; a.UDREI_meters = 2; a.sigma_UDREI = 0.5;
     a.doNotUse = false; fB->satelites = { a }; }
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_2].push_back(fB);

   // Два long-term 24 c разными iodp
   auto l24a = makeMsg<MSG_MIXED_CORRECTIONS_SATELLITE_ERROR> ("2025-01-01 00:01:00");
   l24a->iodp = 1;
   { auto c1 = std::make_shared<VELOCITY_CODE_1>(); c1->prn = 1; c1->t0 = 3600; c1->deltaEcef = { 1, 0, 0 }; c1->deltaRoc = { 0.1, 0, 0 };
     c1->delta_a_f0 = 1e-6; c1->delta_a_f1 = 1e-12; l24a->satellites.push_back(c1); }
   st.parsed_[MESSAGE_TYPE::MIXED_CORRECTIONS_SATELLITE_ERROR].push_back(l24a);

   auto l24b = makeMsg<MSG_MIXED_CORRECTIONS_SATELLITE_ERROR> ("2025-01-01 00:05:10");
   l24b->iodp = 2;
   { auto c1 = std::make_shared<VELOCITY_CODE_1>(); c1->prn = 1; c1->t0 = 3660; c1->deltaEcef = { 2, 0, 0 }; c1->deltaRoc = { 0.2, 0, 0 };
     c1->delta_a_f0 = 2e-6; c1->delta_a_f1 = 2e-12; l24b->satellites.push_back(c1); }
   st.parsed_[MESSAGE_TYPE::MIXED_CORRECTIONS_SATELLITE_ERROR].push_back(l24b);

   st.buildCorrectionIndex();

   Satellite sat(10, SatelliteSystem::TYPE::GPS);

   // До смены маски → выбирается iodp=1
   auto e1 = st.getLongTermCorrection(sat, T("2025-01-01 00:04:00"));
   ASSERT_TRUE(e1.has_value());
   EXPECT_EQ(e1->iodp, 1);
   EXPECT_NEAR(e1->deltaPos.x, 1.0, 1e-12);

   // 00:05:05: маска уже с IODP 2, LT с IODP 2 ещё нет, прежняя несовместима → оценки нет
   EXPECT_FALSE(st.getLongTermCorrection(sat, T("2025-01-01 00:05:05")).has_value());

   // После смены маски и прихода новой LT → выбирается iodp=2
   auto e2 = st.getLongTermCorrection(sat, T("2025-01-01 00:06:00"));
   ASSERT_TRUE(e2.has_value());
   EXPECT_EQ(e2->iodp, 2);
   EXPECT_NEAR(e2->deltaPos.x, 2.0, 1e-12);
}

// ---------- GPS–GLONASS offset: нет интервала ----------
TEST(SBASCorrectionStore_Edge, GpsGlonassOffset_NoMatch) {
   SBASCorrectionStore st;

   st.gpsGloOffsets_.push_back({ T("2025-01-01 00:00:00"), T("2025-01-01 01:00:00"), +3.0 });

   auto v = st.gpsGlonassOffset(T("2025-01-01 02:00:00"));
   EXPECT_FALSE(v.has_value());
}
