#include "bipedal_wheel_controller/estimation/contact_estimator.h"
#include "bipedal_wheel_controller/vmc/VMC.h"
#include <Eigen/Geometry>
#include <urdf/model.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace rm_chassis_controllers;

namespace
{
std::vector<std::string> split(const std::string& line)
{
  std::vector<std::string> result;
  std::istringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ','))
    result.push_back(field);
  return result;
}

Eigen::Isometry3d installation(const urdf::Model& robot)
{
  Eigen::Isometry3d base_imu = Eigen::Isometry3d::Identity();
  auto link = robot.getLink("base_imu");
  while (link && link->name != "base_link")
  {
    const auto& joint = link->parent_joint;
    if (!joint || joint->type != urdf::Joint::FIXED)
      throw std::runtime_error("base_imu installation is not a fixed chain to base_link");
    const auto& p = joint->parent_to_joint_origin_transform;
    Eigen::Isometry3d parent = Eigen::Isometry3d::Identity();
    parent.linear() = Eigen::Quaterniond(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z).toRotationMatrix();
    parent.translation() << p.position.x, p.position.y, p.position.z;
    base_imu = parent * base_imu;
    link = link->getParent();
  }
  if (!link)
    throw std::runtime_error("base_imu or base_link missing");
  return base_imu;
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc != 5)
  {
    std::cerr << "usage: contact_estimator_replay raw.csv controller.yaml robot.urdf estimates.csv\n";
    return 1;
  }
  try
  {
    const auto controller = YAML::LoadFile(argv[2])["controllers"]["chassis_controller"];
    const auto config = controller["contact_estimator"];
    ContactEstimator::Params p;
    const std::pair<const char*, double*> required_fields[] = {
      { "filter_tau", &p.filter_tau }, { "airborne_force", &p.airborne_force },
      { "contact_force", &p.contact_force }, { "airborne_dwell", &p.airborne_dwell },
      { "contact_dwell", &p.contact_dwell }
    };
    for (const auto& field : required_fields)
      *field.second = config[field.first].as<double>();
    const std::pair<const char*, double*> optional_guards[] = {
      { "length_min", &p.length_min }, { "length_max", &p.length_max },
      { "min_jacobian_rcond", &p.min_jacobian_rcond }, { "warmup_time", &p.warmup_time },
      { "max_sample_gap", &p.max_sample_gap }, { "alignment_tolerance", &p.alignment_tolerance }
    };
    for (const auto& guard : optional_guards)
      if (config[guard.first])
        *guard.second = config[guard.first].as<double>();
    p.effective_inertia_mass << config["effective_inertia_mass"][0].as<double>(),
                               config["effective_inertia_mass"][1].as<double>();
    p.link_gravity_mass << config["link_gravity_mass"][0].as<double>(), config["link_gravity_mass"][1].as<double>();
    const double effort_delay = config["effort_delay"].as<double>();
    const double acceleration_delay = config["acceleration_delay"].as<double>();
    const double l1 = controller["l1"].as<double>(), l2 = controller["l2"].as<double>();
    p.length_scale = l1 + l2;
    urdf::Model robot;
    if (!robot.initFile(argv[3]))
      throw std::runtime_error("failed to read robot URDF");
    const auto base_imu = installation(robot);
    p.imu_position_base = base_imu.translation();
    Eigen::Vector3d hip_midpoint = Eigen::Vector3d::Zero();
    for (const char* name : { "left_hip_joint", "right_hip_joint" })
    {
      const auto joint = robot.getJoint(name);
      if (!joint)
        throw std::runtime_error("hip joint missing");
      const auto& position = joint->parent_to_joint_origin_transform.position;
      hip_midpoint += .5 * Eigen::Vector3d(position.x, position.y, position.z);
    }
    const double track = controller["wheel_track"].as<double>();
    for (int side = 0; side < 2; ++side)
    {
      p.virtual_hip_base[side] = hip_midpoint;
      p.virtual_hip_base[side].y() += (side == 0 ? .5 : -.5) * track;
    }
    ContactEstimator estimator;
    if (!estimator.configure(p))
      throw std::runtime_error("invalid contact estimator parameters");
    VMC vmcs[2]{ VMC(l1, l2), VMC(l1, l2) };
    std::ifstream input(argv[1]);
    std::ofstream output(argv[4]);
    if (!input || !output)
      throw std::runtime_error("cannot open CSV input/output");
    std::string line;
    std::getline(input, line);
    const auto header = split(line);
    std::map<std::string, std::size_t> columns;
    for (std::size_t i = 0; i < header.size(); ++i)
      columns.emplace(header[i], i);
    output << std::setprecision(17)
           << "seq,sample_seq,t_sample,t_available,valid_l,valid_r,force_raw_l,force_raw_r,"
              "force_unmatched_l,force_unmatched_r,force_matched_l,force_matched_r,"
              "candidate_air_l,candidate_air_r,candidate_contact_l,candidate_contact_r,state_l,state_r,"
              "filter_reset_l,filter_reset_r,wheel_specific_force_z_l,wheel_specific_force_z_r,"
              "hip_specific_force_z_l,hip_specific_force_z_r,inertial_force_raw_l,inertial_force_raw_r\n";
    const char* states[] = { "UNKNOWN", "CONTACT", "AIRBORNE" };
    double previous_sample = std::numeric_limits<double>::quiet_NaN(), inertia_filtered[2]{};
    long long previous_seq = -1;
    std::size_t count = 0;
    while (std::getline(input, line))
    {
      const auto row = split(line);
      if (row.size() != header.size())
        throw std::runtime_error("truncated raw CSV row");
      auto value = [&](const std::string& name) { return std::stod(row.at(columns.at(name))); };
      const auto seq = static_cast<long long>(value("seq"));
      ContactEstimator::Input x;
      x.time = value("t_state");
      x.effort_time = x.time - effort_delay;
      x.acceleration_time = x.time - acceleration_delay;
      const Eigen::Quaterniond world_imu(value("imu_qw"), value("imu_qx"), value("imu_qy"), value("imu_qz"));
      x.rotation_world_base = world_imu.toRotationMatrix() * base_imu.linear().transpose();
      x.angular_velocity_base = base_imu.linear() * Eigen::Vector3d(value("gyro_ix"), value("gyro_iy"), value("gyro_iz"));
      x.specific_force_base = base_imu.linear() * Eigen::Vector3d(
          value("acc_held_ix"), value("acc_held_iy"), value("acc_held_iz"));
      for (int side = 0; side < 2; ++side)
      {
        const std::string prefix = side == 0 ? "l" : "r";
        auto& vmc = vmcs[side];
        const double phi1 = value("q_" + prefix + "h") + M_PI, phi4 = value("q_" + prefix + "k");
        vmc.calc_jacobian(phi1, phi4);
        vmc.leg_pos(phi1, phi4);
        auto& leg = x.legs[side];
        leg.length = vmc.getPos().L0;
        leg.angle = vmc.getPos().theta;
        leg.jacobian = vmc.jacobian();
        const Eigen::Vector2d rates = leg.jacobian * Eigen::Vector2d(value("dq_" + prefix + "h"), value("dq_" + prefix + "k"));
        leg.length_rate = rates[0];
        leg.angle_rate = rates[1];
        leg.effort << value("tau_held_" + prefix + "h"), value("tau_held_" + prefix + "k");
        // Same float coefficients as the current controller; never read the logged spring/contact truth.
        leg.spring_force = ((2094.45f * leg.length - 3091.28f) * leg.length + 1408.375f) * leg.length - 80.91f;
        leg.valid = std::isfinite(leg.length) && std::isfinite(leg.angle) && rates.allFinite() &&
                    leg.jacobian.allFinite() && leg.effort.allFinite();
      }
      const auto out = estimator.update(x);
      const auto& left = out.legs[0];
      const auto& right = out.legs[1];
      double unmatched[2];
      for (int side = 0; side < 2; ++side)
      {
        const auto& leg = out.legs[side];
        if (leg.filter_reset)
          inertia_filtered[side] = leg.inertial_force_raw;
        else if (std::isfinite(leg.inertial_force_raw) && std::isfinite(previous_sample))
          inertia_filtered[side] += -std::expm1(-(out.sample_time - previous_sample) / p.filter_tau) *
                                    (leg.inertial_force_raw - inertia_filtered[side]);
        unmatched[side] = leg.force_raw - leg.inertial_force_raw + inertia_filtered[side];
      }
      output << seq << ',' << (std::isfinite(out.sample_time) ? previous_seq : -1) << ','
             << out.sample_time << ',' << out.available_time << ',' << left.valid << ',' << right.valid << ','
             << left.force_raw << ',' << right.force_raw << ',' << unmatched[0] << ',' << unmatched[1] << ','
             << left.force << ',' << right.force << ',' << left.airborne_candidate << ',' << right.airborne_candidate << ','
             << left.contact_candidate << ',' << right.contact_candidate << ',' << states[static_cast<int>(left.state)] << ','
             << states[static_cast<int>(right.state)] << ',' << left.filter_reset << ',' << right.filter_reset << ','
             << left.wheel_specific_force_z << ',' << right.wheel_specific_force_z << ','
             << left.hip_specific_force_z << ',' << right.hip_specific_force_z << ','
             << left.inertial_force_raw << ',' << right.inertial_force_raw << '\n';
      previous_seq = seq;
      previous_sample = out.sample_time;
      ++count;
    }
    if (count == 0)
      throw std::runtime_error("raw.csv contains no complete physics steps");
    std::cout << "Replayed " << count << " rows through the production ContactEstimator; no truth fields consumed\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
