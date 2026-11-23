#include <gtest/gtest.h>

#include <QFile>
#include <QTemporaryDir>
#include <QTextStream>

#include "modules/IO/dcbparser.h"

using namespace io;

// ---------- DCB: значение DSB читается по всему полю со знаком ----------
// Три строки DSB C1C−C2P в формате .BSX: R02 и R03 — дословно из IPG_20260690000_01D_01D_DCB.BSX (2026-03-10);
// R27 — синтетическая: значение ≥ 10 нс со знаком проверяет ширину поля. Поле __ESTIMATED_VALUE____ — столбцы
// 70–90 (счёт с 0) по строке заголовка *BIAS SVN_ … самого файла
TEST(DCBParser, ParseGlonassL3L1Bias_ReadsSignedValueField) {
   QTemporaryDir dir;

   ASSERT_TRUE(dir.isValid());
   const QString path = dir.filePath("test.BSX");

   {
      QFile file(path);

      ASSERT_TRUE(file.open(QIODevice::WriteOnly | QIODevice::Text));
      QTextStream out(&file);

      out << "+BIAS/SOLUTION\n"
             "*BIAS SVN_ PRN STATION__ OBS1 OBS2 BIAS_START____ BIAS_END______ UNIT __ESTIMATED_VALUE____ _STD_DEV___\n"
             " DSB  R747 R02           C1C  C2P  2026:069:00000 2026:070:00000 ns                 -1.6879      0.5738\n"
             " DSB  R744 R03           C1C  C2P  2026:069:00000 2026:070:00000 ns                  1.5390      0.5499\n"
             " DSB  R999 R27           C1C  C2P  2026:069:00000 2026:070:00000 ns                -12.3456      0.5000\n"
             "-BIAS/SOLUTION\n";
   }

   const auto bias = DCBParser::parseGlonassL3L1Bias(path);

   ASSERT_EQ(bias.size(), 3u);
   EXPECT_DOUBLE_EQ(bias.at(Satellite(2, SatelliteSystem::TYPE::GLONASS)),  -1.6879);
   EXPECT_DOUBLE_EQ(bias.at(Satellite(3, SatelliteSystem::TYPE::GLONASS)),   1.5390);
   EXPECT_DOUBLE_EQ(bias.at(Satellite(27, SatelliteSystem::TYPE::GLONASS)), -12.3456);
}
