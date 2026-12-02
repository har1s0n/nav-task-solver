// gtest
#include <gtest/gtest.h>

#define private public
#include "modules/IO/sbascorrectionstore.h"
#undef private

#include <inav/SBAS>
#include <memory>
#include <optional>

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

// ---------- ЭТАП 1: PRN mask → resolveLocalIndex ----------
TEST(SBASCorrectionStore, PrnMaskResolve) {
   SBASCorrectionStore st;

   // Синтетическая PRN_MASK на 2 спутника: локальные индексы 10 (GPS, PRN=10) и 42 (GLO, PRN=5)
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");
   {
      m1->activePsps = { 10, 42 };
      MSG_PRN_MASK::Satelite_PRN sGPS;
      sGPS.satId = 10; sGPS.systemSat = PURPOSE_SYSTEM::GPS;
      MSG_PRN_MASK::Satelite_PRN sGLO;
      sGLO.satId    = 5;  sGLO.systemSat = PURPOSE_SYSTEM::GLONASS;
      m1->satelites = { sGPS, sGLO };
   }

   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   st.buildCorrectionIndex();

   auto satGPS = st.resolveByLocalIndex(10, T("2025-01-01 00:05:00"));
   ASSERT_TRUE(satGPS.has_value());
   EXPECT_EQ(satGPS->getSystem(), SatelliteSystem::TYPE::GPS);
   EXPECT_EQ(satGPS->m_number,    10);

   auto satGLO = st.resolveByLocalIndex(42, T("2025-01-01 00:05:00"));
   ASSERT_TRUE(satGLO.has_value());
   EXPECT_EQ(satGLO->getSystem(), SatelliteSystem::TYPE::GLONASS);
   EXPECT_EQ(satGLO->getNumber(), 5);

   auto none = st.resolveByLocalIndex(99, T("2025-01-01 00:10:00"));
   EXPECT_FALSE(none.has_value());
}

// ---------- ЭТАП 2: FAST/UDRE/DEG и udreSigmaEff ----------
// Стор для проверок деградации быстрых поправок: маска из одного НКА (GPS PRN 10, IODP 2);
// MT2 в 00:00:10 — UDREI с σ²_UDRE = 1,0 м², IODF 1; MT7 в 00:00:15 — a_i = 15, t_lat = 2 с;
// MT10 в 00:00:12 с заданным RSS_UDRE (без MT10, если значение не задано).
// Контрольные значения посчитаны вручную по ИКД СДКМ ред. 2.0, И.4.4 ф. (И.29) при запросе
// в 00:00:20 (t_u — время MT2 с UDREI): ε_fc = a·(t − t_u + t_lat)²/2 = 0,0058·(10 + 2)²/2 = 0,4176 м.
static void fillDegradationCase(SBASCorrectionStore& st, std::optional<uint> rssUdre) {
   // PRN mask (локальный 10 -> GPS PRN=10)
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m1->satelites = { s }; }
   m1->iodp = 2; // = IODP сообщений (ИКД СДКМ, Г.6.2.2)
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // FAST type2 с UDREI и iodf/iodp
   // satNum — порядковый номер НКА в маске (ИКД СДКМ, §7.2), а не номер ПСП
   auto f2 = makeMsg<MSG_FAST_CORRECTIONS> ("2025-01-01 00:00:10");
   f2->iodf = 1; f2->iodp = 2;
   { MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION s;
     s.satNum      = 1; s.UDREI = 4; s.UDREI_meters = 4.0; s.sigma_UDREI = 1.0; s.doNotUse = false;
     f2->satelites = { s }; }
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_2].push_back(f2);

   // DEG (Type 7): a_i = 15 -> a = 0,0058 м/с² (ИКД СДКМ, табл. 26); t_lat = 2 с (табл. 25)
   auto d7 = makeMsg<MSG_FAST_CORRECTION_DEGRADATION_FACTOR> ("2025-01-01 00:00:15");
   d7->iodp = 2; d7->tl = 2;
   { MSG_FAST_CORRECTION_DEGRADATION_FACTOR::Satelite_PRN_FCD s;
     s.satNum      = 1; s.a_i = 15; s.a = 0.0058; s.doNotUse = false;
     d7->satelites = { s }; }
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTION_DEGRADATION_FACTOR].push_back(d7);

   // DEG (Type 10): RSS_UDRE (ИКД СДКМ, табл. 27)
   if (rssUdre) {
      auto p10 = makeMsg<MSG_DEGRADATION_PARAMETERS> ("2025-01-01 00:00:12");
      p10->RSS_udre = *rssUdre;
      st.parsed_[MESSAGE_TYPE::DEGRADATION_PARAMETERS].push_back(p10);
   }

   st.buildCorrectionIndex();
}

TEST(SBASCorrectionStore, FastUdreDegradation) {
   SBASCorrectionStore st;
   fillDegradationCase(st, 0u);

   Satellite sat(10, SatelliteSystem::TYPE::GPS);

   // Запрос через 10 с после MT2: UDREI действует 18 с (ИКД СДКМ, табл. Г.2)
   // Базовая σ^2 из UDRE (1.0 м^2)
   auto s2 = st.udreSigma_m2(sat, T("2025-01-01 00:00:20"));
   ASSERT_TRUE(s2.has_value());
   EXPECT_NEAR(*s2, 1.0, 1e-9);

   // И.26 при RSS_UDRE = 0, δUDRE = 1: σ²_flt = (σ_UDRE + ε_fc)² = (1,0 + 0,4176)² = 2,00958976 м²
   auto eff = st.udreSigmaEff_m2(sat, T("2025-01-01 00:00:20"));
   ASSERT_TRUE(eff.has_value());
   EXPECT_NEAR(*eff, 2.00958976, 1e-9);

   // fastIodf/iodp
   auto iodf = st.fastIodf(sat, T("2025-01-01 00:00:20"));
   auto iodp = st.fastIodp(sat, T("2025-01-01 00:00:20"));
   ASSERT_TRUE(iodf.has_value()); ASSERT_TRUE(iodp.has_value());
   EXPECT_EQ(*iodf, 1); EXPECT_EQ(*iodp, 2);
}

TEST(SBASCorrectionStore, FastUdreDegradation_RssUdre1) {
   SBASCorrectionStore st;
   fillDegradationCase(st, 1u);

   // И.26 при RSS_UDRE = 1, δUDRE = 1: σ²_flt = σ²_UDRE + ε_fc² = 1,0 + 0,4176² = 1,17438976 м²
   auto eff = st.udreSigmaEff_m2(Satellite(10, SatelliteSystem::TYPE::GPS), T("2025-01-01 00:00:20"));
   ASSERT_TRUE(eff.has_value());
   EXPECT_NEAR(*eff, 1.17438976, 1e-9);
}

TEST(SBASCorrectionStore, FastUdreDegradation_NoMt10IsLinear) {
   SBASCorrectionStore st;
   fillDegradationCase(st, std::nullopt);

   // Без действующего MT10 — как при RSS_UDRE = 0 ([ТП], решение 2026-11-21):
   // σ²_flt = (1,0 + 0,4176)² = 2,00958976 м²
   auto eff = st.udreSigmaEff_m2(Satellite(10, SatelliteSystem::TYPE::GPS), T("2025-01-01 00:00:20"));
   ASSERT_TRUE(eff.has_value());
   EXPECT_NEAR(*eff, 2.00958976, 1e-9);
}

// ---------- ЭТАП 3: LONG-TERM 24/25 и выбор по IODP и наличию скорости ----------
TEST(SBASCorrectionStore, LongTermSelectionIODPAndVelocity) {
   SBASCorrectionStore st;

   // PRN mask (локальный 10 -> GPS PRN=10)
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10 };
   { MSG_PRN_MASK::Satelite_PRN s; s.satId = 10; s.systemSat = PURPOSE_SYSTEM::GPS; m1->satelites = { s }; }
   m1->iodp = 3; // IODP маски; LT используется только при совпадении (ИКД СДКМ, Г.6.2.2)
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // FAST с IODP маски
   // satNum и prn — порядковый номер НКА в маске (ИКД СДКМ, §7.2), а не номер ПСП
   auto f2 = makeMsg<MSG_FAST_CORRECTIONS> ("2025-01-01 00:00:20");
   f2->iodf = 3; f2->iodp = 3;
   { MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION s;
     s.satNum      = 1; s.UDREI = 2; s.UDREI_meters = 2.0; s.sigma_UDREI = 0.5; s.doNotUse = false;
     f2->satelites = { s }; }
   st.parsed_[MESSAGE_TYPE::FAST_CORRECTIONS_2].push_back(f2);

   // LONG-TERM Type 25: IODP передаётся в каждом блоке VELOCITY_CODE (s.iodp)
   auto l25 = makeMsg<MSG_LONG_TERM_SATELLITE_ERROR_CORRECTIONS> ("2025-01-01 00:01:00");
   {
      // Code 1 — имеет скорость и t0
      VELOCITY_CODE_1 c1;
      c1.prn        = 1; c1.t0 = 3600; c1.deltaEcef = { 1.0, 2.0, 3.0 }; c1.deltaRoc = { 0.1, 0.2, 0.3 };
      c1.delta_a_f0 = 2.5e-6; c1.delta_a_f1 = 1.0e-12; c1.iodp = 2; // чужой IODP: не совпадает с маской
      l25->satellites_code_1.push_back(c1);
   }
   st.parsed_[MESSAGE_TYPE::LONG_TERM_SATELLITE_ERROR_CORRECTIONS].push_back(l25);

   // LONG-TERM Type 24 (имеет m->iodp)
   auto l24 = makeMsg<MSG_MIXED_CORRECTIONS_SATELLITE_ERROR> ("2025-01-01 00:01:30");
   {
      l24->iodp = 3; // = IODP маски
      // Вставим long-term Code 1 в поле satellites (как base VELOCITY_CODE)
      auto c1 = std::make_shared<VELOCITY_CODE_1>();
      c1->prn        = 1; c1->t0 = 3700; c1->deltaEcef = { 4.0, 5.0, 6.0 }; c1->deltaRoc = { 0.4, 0.5, 0.6 };
      c1->delta_a_f0 = 3.5e-6; c1->delta_a_f1 = 2.0e-12;
      l24->satellites.push_back(c1);
      // Добавим fast часть, чтобы store заполнил таймлайн fast (не критично для этого теста)
      l24->fast_correction.iodf = 3; l24->fast_correction.iodp = 3;
      MSG_FAST_CORRECTIONS::Satelite_PRN_FAST_CORRECTION fs; fs.satNum = 1; fs.UDREI = 2; fs.UDREI_meters = 2.0; fs.sigma_UDREI = 0.5;
      fs.doNotUse                    = false;
      l24->fast_correction.satelites = { fs };
   }
   st.parsed_[MESSAGE_TYPE::MIXED_CORRECTIONS_SATELLITE_ERROR].push_back(l24);

   st.buildCorrectionIndex();

   Satellite sat(10, SatelliteSystem::TYPE::GPS);
   auto e = st.getLongTermCorrection(sat, T("2025-01-01 00:02:00"));
   ASSERT_TRUE(e.has_value());
   // Выбирается Type 24: самая свежая запись в окне с IODP маски
   EXPECT_EQ(e->iodp, 3);
   EXPECT_TRUE(e->hasVelocity);
   EXPECT_NEAR(e->deltaPos.x, 4.0,     1e-12);
   EXPECT_NEAR(e->deltaVel.x, 0.4,     1e-12);
   EXPECT_NEAR(e->deltaAf0,   3.5e-6,  1e-15);
   EXPECT_NEAR(e->deltaAf1,   2.0e-12, 1e-18);

   // В 00:01:15 в окне только Type 25 с чужим IODP: оценки нет (ИКД СДКМ, Г.6.2.2)
   EXPECT_FALSE(st.getLongTermCorrection(sat, T("2025-01-01 00:01:15")).has_value());
}

// Характеризация путей без скорости (code 0) MT25 и MT24 перед срезом Р6д: t0 — секунда суток
// приёма, скорость и δa_f1 — 0, окно — 360 с от приёма. Контрольные значения — из входов вручную
TEST(SBASCorrectionStore, LongTermCode0FromMt25AndMt24) {
   SBASCorrectionStore st;

   // PRN mask: порядковые номера 1 и 2 → GPS PRN 10 и 11, IODP маски 3
   auto m1 = makeMsg<MSG_PRN_MASK> ("2025-01-01 00:00:00");

   m1->activePsps = { 10, 11 };
   {
      MSG_PRN_MASK::Satelite_PRN a; a.satId = 10; a.systemSat = PURPOSE_SYSTEM::GPS;
      MSG_PRN_MASK::Satelite_PRN b; b.satId = 11; b.systemSat = PURPOSE_SYSTEM::GPS;
      m1->satelites = { a, b };
   }
   m1->iodp = 3;
   st.parsed_[MESSAGE_TYPE::PRN_MASK].push_back(m1);

   // MT25, code 0, НКА 1 (PRN 10): IODP — в блоке (s.iodp)
   auto l25 = makeMsg<MSG_LONG_TERM_SATELLITE_ERROR_CORRECTIONS> ("2025-01-01 00:01:00");
   {
      VELOCITY_CODE_0 c0;
      c0.prn        = 1; c0.iode = 7; c0.iodp = 3; c0.deltaEcef = { 1.0, 2.0, 3.0 };
      c0.delta_a_f0 = 2.5e-6;
      l25->satellites_code_0.push_back(c0);
   }
   st.parsed_[MESSAGE_TYPE::LONG_TERM_SATELLITE_ERROR_CORRECTIONS].push_back(l25);

   // MT24, code 0, НКА 2 (PRN 11): IODP — сообщения (m->iodp), IODP блока не задан
   auto l24 = makeMsg<MSG_MIXED_CORRECTIONS_SATELLITE_ERROR> ("2025-01-01 00:01:30");
   {
      l24->iodp = 3;
      auto c0 = std::make_shared<VELOCITY_CODE_0>();
      c0->prn        = 2; c0->iode = 9; c0->deltaEcef = { 4.0, 5.0, 6.0 };
      c0->delta_a_f0 = 3.5e-6;
      l24->satellites.push_back(c0);
   }
   st.parsed_[MESSAGE_TYPE::MIXED_CORRECTIONS_SATELLITE_ERROR].push_back(l24);

   st.buildCorrectionIndex();

   const auto hms = [](const QDateTime& t) { return t.toString("hh:mm:ss").toStdString(); };

   // MT25: приём 00:01:00 → t0 = 60 с, окно до 00:07:00
   auto e25 = st.getLongTermCorrection(Satellite(10, SatelliteSystem::TYPE::GPS), T("2025-01-01 00:02:00"));
   ASSERT_TRUE(e25.has_value());
   EXPECT_EQ(hms(e25->recvTime), "00:01:00");
   EXPECT_EQ(hms(e25->start),    "00:01:00");
   EXPECT_EQ(hms(e25->end),      "00:07:00");
   EXPECT_EQ(e25->iod,  7);
   EXPECT_EQ(e25->iodp, 3);
   EXPECT_EQ(e25->t0,   60);
   EXPECT_DOUBLE_EQ(e25->deltaPos.x, 1.0);
   EXPECT_DOUBLE_EQ(e25->deltaPos.y, 2.0);
   EXPECT_DOUBLE_EQ(e25->deltaPos.z, 3.0);
   EXPECT_DOUBLE_EQ(e25->deltaVel.x, 0.0);
   EXPECT_DOUBLE_EQ(e25->deltaVel.y, 0.0);
   EXPECT_DOUBLE_EQ(e25->deltaVel.z, 0.0);
   EXPECT_FALSE(e25->hasVelocity);
   EXPECT_DOUBLE_EQ(e25->deltaAf0, 2.5e-6);
   EXPECT_DOUBLE_EQ(e25->deltaAf1, 0.0);
   EXPECT_TRUE(e25->source == LongTermCorrectionEntry::Source::From25);

   // MT24: приём 00:01:30 → t0 = 90 с, окно до 00:07:30
   auto e24 = st.getLongTermCorrection(Satellite(11, SatelliteSystem::TYPE::GPS), T("2025-01-01 00:02:00"));
   ASSERT_TRUE(e24.has_value());
   EXPECT_EQ(hms(e24->recvTime), "00:01:30");
   EXPECT_EQ(hms(e24->start),    "00:01:30");
   EXPECT_EQ(hms(e24->end),      "00:07:30");
   EXPECT_EQ(e24->iod,  9);
   EXPECT_EQ(e24->iodp, 3);
   EXPECT_EQ(e24->t0,   90);
   EXPECT_DOUBLE_EQ(e24->deltaPos.x, 4.0);
   EXPECT_DOUBLE_EQ(e24->deltaPos.y, 5.0);
   EXPECT_DOUBLE_EQ(e24->deltaPos.z, 6.0);
   EXPECT_DOUBLE_EQ(e24->deltaVel.x, 0.0);
   EXPECT_DOUBLE_EQ(e24->deltaVel.y, 0.0);
   EXPECT_DOUBLE_EQ(e24->deltaVel.z, 0.0);
   EXPECT_FALSE(e24->hasVelocity);
   EXPECT_DOUBLE_EQ(e24->deltaAf0, 3.5e-6);
   EXPECT_DOUBLE_EQ(e24->deltaAf1, 0.0);
   EXPECT_TRUE(e24->source == LongTermCorrectionEntry::Source::From24);
}

// ---------- ЭТАП 4: IONO 18/26 — билинейная интерполяция ----------
TEST(SBASCorrectionStore, IonoBilinearInterpolation) {
   SBASCorrectionStore st;

   // Type 18: снимок Band=0, IODI=1, 4 узла клетки 5×5° (ИКД СДКМ, И.3.2.1):
   // (lat,lon) в градусах: (10,20), (10,25), (15,20), (15,25)
   // idPoint условные: 1,2,3,4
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

   // Type 26: те же узлы, IODI=1, значения задержки: z11=2, z21=4, z12=6, z22=8 м; сигма — 0.25 м^2 везде
   auto igp26 = makeMsg<MSG_IONOSPHERIC_DELAY_CORRECTIONS> ("2025-01-01 00:00:30");
   igp26->numberBand = 0; igp26->iod = 1;
   {
      MSG_IONOSPHERIC_DELAY_CORRECTIONS::BlockPoint b;
      b.idPoint = 1; b.igp = 2.0; b.sigma_give = 0.25; igp26->points.push_back(b);
      b.idPoint = 2; b.igp = 4.0; b.sigma_give = 0.25; igp26->points.push_back(b);
      b.idPoint = 3; b.igp = 6.0; b.sigma_give = 0.25; igp26->points.push_back(b);
      b.idPoint = 4; b.igp = 8.0; b.sigma_give = 0.25; igp26->points.push_back(b);
   }
   st.parsed_[MESSAGE_TYPE::IONOSPHERIC_DELAY_CORRECTIONS].push_back(igp26);

   st.buildCorrectionIndex();

   // IPP в центре клетки: (12.5°, 22.5°)
   double vdelay = 0.0, varv = 0.0;
   bool   ok = st.ionoVerticalAt(qDegreesToRadians(12.5), qDegreesToRadians(22.5),
                                 T("2025-01-01 00:01:00"), vdelay, varv);
   ASSERT_TRUE(ok);
   // Билинейно в центре — среднее: (2+4+6+8)/4 = 5
   EXPECT_NEAR(vdelay, 5.0,    1e-9);
   // σ²_UIVE = Σ Wn·σ²n,ionogrid (ИКД СДКМ, И.4.7 ф. (И.36)); в центре Wn = 0.25 (ф. (И.15))
   // → 4·0.25·0.25 = 0.25 м²
   EXPECT_NEAR(varv,   0.25,   1e-12);
}

// ---------- ЭТАП 5: GPS–GLONASS offset ----------
TEST(SBASCorrectionStore, GpsGlonassOffset) {
   SBASCorrectionStore st;

   st.gpsGloOffsets_.push_back({ T("2025-01-01 00:00:00"), T("2025-01-01 12:00:00"), +3.0 });
   st.gpsGloOffsets_.push_back({ T("2025-01-01 12:00:00"), T("2025-01-02 00:00:00"), +3.1 });

   auto a = st.gpsGlonassOffset(T("2025-01-01 08:00:00"));
   auto b = st.gpsGlonassOffset(T("2025-01-01 16:00:00"));
   ASSERT_TRUE(a.has_value()); ASSERT_TRUE(b.has_value());
   EXPECT_DOUBLE_EQ(*a, 3.0);
   EXPECT_DOUBLE_EQ(*b, 3.1);
}
