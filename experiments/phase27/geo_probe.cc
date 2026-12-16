#include <iostream>
#include <iomanip>
#include <gazebo/common/SphericalCoordinates.hh>

int main() {
  using gazebo::common::SphericalCoordinates;
  const ignition::math::Angle latitude(42.6 * 3.141592653589793 / 180.);
  const ignition::math::Angle longitude(-5.57 * 3.141592653589793 / 180.);
  const SphericalCoordinates datum(SphericalCoordinates::EARTH_WGS84,
                                  latitude, longitude, 840., ignition::math::Angle(0));
  std::cout << std::setprecision(15);
  for (const auto point : {ignition::math::Vector3d(0,0,0), ignition::math::Vector3d(1,0,0),
                            ignition::math::Vector3d(0,1,0)}) {
    std::cout << point << " -> " << datum.SphericalFromLocal(point) << '\n';
  }
}
