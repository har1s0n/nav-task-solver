#include <QCoreApplication>
#include <QDebug>

#include "application.h"

int main(int argc, char* argv[]) {
   QCoreApplication a(argc, argv);

   ApplicationConfig config;

   // config.sp3Path             = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-04-09/Sta24134.sp3";
   // config.rinexNavGlonassPath = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-04-09/Brdc0990.26g";
   // config.rinexNavGpsPath     = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-04-09/Brdc0990.26n";
   // config.sbasPath            = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-04-09/2026-04-09_backup_sisnet.csv";
   // config.dcbPath             = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-04-09/IPG_20260990000_01D_01D_DCB.BSX";
   // config.antexPath           = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-04-09/igs20.atx";
   // config.constGpsPath        = "/Users/tarasovevgenij/qt-projects/nav-task-solver/docs/2026_sisnet/2026-04-09/Const_260730.gps";
   // config.constGloPath        = "/Users/tarasovevgenij/qt-projects/nav-task-solver/docs/2026_sisnet/2026-04-09/Const_260730.glo";
   // config.constSvnMapPath     = "/Users/tarasovevgenij/qt-projects/nav-task-solver/docs/2026_sisnet/2026-04-09/svn_map.txt";

   config.sp3Path             = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/SP3/2026/Sta24092.sp3";
   config.rinexNavGlonassPath = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/BRDC_GLONASS/2026/Brdc0690.26g";
   config.rinexNavGpsPath     = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/BRDC_GPS/2026/Brdc0690.26n";
   config.sbasPath            = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/SBAS/10-03-2026.csv";
   config.dcbPath             = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/BSX/2026/IPG_20260690000_01D_01D_DCB.BSX";
   config.antexPath           = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/ATX/IGS_20.atx";
   config.constGpsPath        = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/GPS_PARAM/2026/Const_260310.gps";
   config.constGloPath        = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/GLO_PARAM/2026/Const_260310.glo";
   config.constSvnMapPath     = "/Users/tarasovevgenij/Documents/2026_sisnet/2026-03-10/SVN_MAP/svn_map.txt";

   Application navApp;

   if (!navApp.initialize(config)) {
      return 1;
   }

   return navApp.run();
}
