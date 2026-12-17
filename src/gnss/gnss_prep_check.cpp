// Diagnostic entry point that runs only prepareGnssDd without the VIO front end.
#include "gnss/gnss_prep.h"

#include <cstdio>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  gio::GnssPrepOptions options;
  options.rover_obs = argc > 1 ? argv[1]
                               : "E:/jo_gvil/great_Dataset/campus01/GNSS/rover/campus-day.20O";
  options.base_obs = argc > 2
                         ? argv[2]
                         : "E:/jo_gvil/great_Dataset/campus01/GNSS/base/WUH200CHN_R_20203010000_01D_30S_MO.rnx";
  options.nav = argc > 3
                    ? argv[3]
                    : "E:/jo_gvil/great_Dataset/campus01/GNSS/eph/BRDM00DLR_S_20203010000_01D_MN.rnx";
  options.start = argc > 4 ? std::stod(argv[4]) : 180589.0;
  options.end = argc > 5 ? std::stod(argv[5]) : 180649.9;
  options.base_ecef = Eigen::Vector3d(-2267750.1464, 5009154.5069, 3221294.3799);
  options.lever_body = Eigen::Vector3d::Zero();
  options.code_sigma = 0.6;
  options.phase_sigma = 0.05;
  if (argc > 6) options.phase_sigma = std::stod(argv[6]);
  if (argc > 7) options.code_outlier_threshold = std::stod(argv[7]);

  std::vector<gio::GnssDdEpoch> epochs;
  std::string error;
  if (!gio::prepareGnssDd(options, &epochs, &error)) {
    std::fprintf(stderr, "gnss_prep_check: %s\n", error.c_str());
    return 1;
  }
  std::printf("gnss_prep_check: %zu epoch(s)\n", epochs.size());
  for (const gio::GnssDdEpoch& epoch : epochs) {
    std::printf("%.3f code %zu phase %zu\n", epoch.stamp, epoch.code.size(), epoch.phase.size());
  }
  return 0;
}
