// exportar_dataset_v2 (16/11): le um .data do slam_toolbox SOMENTE LEITURA e exporta scans em JSON.
// v1 abortava com karto::Exception: Dataset::LoadFromFile desserializa m_Lasers mas NAO registra os
// sensores no SensorManager (so Dataset::Add registra); GetLaserRangeFinder() procura pelo nome no
// SensorManager e lanca "not registered". Aqui cada laser e registrado depois da carga.
// Uso: exportar_dataset_v2 <arquivo.data> <saida.json> [x y raio]
//   sem x y raio: os 10 primeiros scans; com: tambem todos com pose corrigida a < raio de (x, y).
#include <karto_sdk/Karto.h>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>

static void pose(std::ostream& o, const karto::Pose2& p)
{ o << '[' << p.GetX() << ',' << p.GetY() << ',' << p.GetHeading() << ']'; }

int main(int argc, char** argv)
{
  if (argc != 3 && argc != 6) { std::cerr << "uso: " << argv[0] << " arquivo.data saida.json [x y raio]\n"; return 2; }
  bool filtro = argc == 6;
  double fx = filtro ? atof(argv[3]) : 0, fy = filtro ? atof(argv[4]) : 0, fr = filtro ? atof(argv[5]) : 0;
  try {
    karto::Dataset d;
    d.LoadFromFile(argv[1]);
    std::cerr << "lasers no dataset: " << d.GetLasers().size() << ", dados: " << d.GetData().size() << "\n";
    for (auto* obj : d.GetLasers()) {
      auto* s = dynamic_cast<karto::Sensor*>(obj);
      if (!s) continue;
      std::cerr << "registrando sensor '" << s->GetName().ToString() << "'\n";
      karto::SensorManager::GetInstance()->RegisterSensor(s, true);
    }
    std::ofstream o(argv[2]);
    o << std::setprecision(15) << "{\"fonte\":\"" << argv[1] << "\",\"scans\":[";
    int n = 0, total = 0;
    for (const auto& kv : d.GetData()) {
      auto* s = dynamic_cast<karto::LocalizedRangeScan*>(kv.second);
      if (!s) continue;
      ++total;
      const karto::Pose2 pc = s->GetCorrectedPose();
      bool primeiro = total <= 10;
      bool perto = filtro && std::hypot(pc.GetX() - fx, pc.GetY() - fy) < fr;
      if (!primeiro && !perto) continue;
      if (n++) o << ',';
      auto* l = s->GetLaserRangeFinder();
      o << "{\"id\":" << kv.first << ",\"ordem\":" << total << ",\"tempo\":" << s->GetTime()
        << ",\"sensor\":\"" << s->GetSensorName().ToString() << "\",\"pose\":";
      pose(o, pc);
      o << ",\"odom\":"; pose(o, s->GetOdometricPose());
      o << ",\"offset\":"; pose(o, l->GetOffsetPose());
      o << ",\"angle_min\":" << l->GetMinimumAngle() << ",\"angle_increment\":" << l->GetAngularResolution()
        << ",\"range_min\":" << l->GetMinimumRange() << ",\"range_max\":" << l->GetMaximumRange() << ",\"ranges\":[";
      for (unsigned i = 0; i < s->GetNumberOfRangeReadings(); i++) {
        if (i) o << ',';
        double r = s->GetRangeReadings()[i];
        if (std::isfinite(r)) o << r; else o << "null";
      }
      o << "]}";
    }
    o << "],\"total_scans\":" << total << "}";
    std::cerr << "exportados " << n << " de " << total << " scans\n";
    // Nao deixar o destrutor do Dataset desregistrar/apagar em ordem errada: sair direto.
    o.close();
    std::_Exit(0);
  } catch (const karto::Exception& e) {
    std::cerr << "karto::Exception: " << e.GetErrorMessage() << "\n";
    return 3;
  } catch (const std::exception& e) {
    std::cerr << "std::exception: " << e.what() << "\n";
    return 4;
  }
}
