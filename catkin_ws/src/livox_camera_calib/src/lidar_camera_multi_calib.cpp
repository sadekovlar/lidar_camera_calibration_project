#include "ceres/ceres.h"
#include "include/common.h"
#include "include/lidar_camera_calib.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/core/eigen.hpp>

using namespace std;

// Data path
string image_path;
string pcd_path;
string result_path;
int data_num;

// Camera config
vector<double> camera_matrix;
vector<double> dist_coeffs;
double width;
double height;

// Calib config
bool use_rough_calib;
string calib_config_file;
// instrins matrix
Eigen::Matrix3d inner;
// Distortion coefficient
Eigen::Vector4d distor;
Eigen::Vector4d quaternion;
Eigen::Vector3d transation;

// Normal pnp solution
class pnp_calib {
public:
  pnp_calib(PnPData p) { pd = p; }
  template <typename T>
  bool operator()(const T *_q, const T *_t, T *residuals) const {
    Eigen::Matrix<T, 3, 3> innerT = inner.cast<T>();
    Eigen::Matrix<T, 4, 1> distorT = distor.cast<T>();
    Eigen::Quaternion<T> q_incre{_q[3], _q[0], _q[1], _q[2]};
    Eigen::Matrix<T, 3, 1> t_incre{_t[0], _t[1], _t[2]};
    Eigen::Matrix<T, 3, 1> p_l(T(pd.x), T(pd.y), T(pd.z));
    Eigen::Matrix<T, 3, 1> p_c = q_incre.toRotationMatrix() * p_l + t_incre;
    Eigen::Matrix<T, 3, 1> p_2 = innerT * p_c;
    T uo = p_2[0] / p_2[2];
    T vo = p_2[1] / p_2[2];
    const T &fx = innerT.coeffRef(0, 0);
    const T &cx = innerT.coeffRef(0, 2);
    const T &fy = innerT.coeffRef(1, 1);
    const T &cy = innerT.coeffRef(1, 2);
    T xo = (uo - cx) / fx;
    T yo = (vo - cy) / fy;
    T r2 = xo * xo + yo * yo;
    T r4 = r2 * r2;
    T distortion = 1.0 + distorT[0] * r2 + distorT[1] * r4;
    T xd = xo * distortion + (distorT[2] * xo * yo + distorT[2] * xo * yo) +
           distorT[3] * (r2 + xo * xo + xo * xo);
    T yd = yo * distortion + distorT[3] * xo * yo + distorT[3] * xo * yo +
           distorT[2] * (r2 + yo * yo + yo * yo);
    T ud = fx * xd + cx;
    T vd = fy * yd + cy;
    residuals[0] = ud - T(pd.u);
    residuals[1] = vd - T(pd.v);
    return true;
  }
  static ceres::CostFunction *Create(PnPData p) {
    return (
        new ceres::AutoDiffCostFunction<pnp_calib, 2, 4, 3>(new pnp_calib(p)));
  }

private:
  PnPData pd;
};

// pnp calib with direction vector
class vpnp_calib {
public:
  vpnp_calib(VPnPData p) { pd = p; }
  template <typename T>
  bool operator()(const T *_q, const T *_t, T *residuals) const {
    Eigen::Matrix<T, 3, 3> innerT = inner.cast<T>();
    Eigen::Matrix<T, 4, 1> distorT = distor.cast<T>();
    Eigen::Quaternion<T> q_incre{_q[3], _q[0], _q[1], _q[2]};
    Eigen::Matrix<T, 3, 1> t_incre{_t[0], _t[1], _t[2]};
    Eigen::Matrix<T, 3, 1> p_l(T(pd.x), T(pd.y), T(pd.z));
    Eigen::Matrix<T, 3, 1> p_c = q_incre.toRotationMatrix() * p_l + t_incre;
    Eigen::Matrix<T, 3, 1> p_2 = innerT * p_c;
    T uo = p_2[0] / p_2[2];
    T vo = p_2[1] / p_2[2];
    const T &fx = innerT.coeffRef(0, 0);
    const T &cx = innerT.coeffRef(0, 2);
    const T &fy = innerT.coeffRef(1, 1);
    const T &cy = innerT.coeffRef(1, 2);
    T xo = (uo - cx) / fx;
    T yo = (vo - cy) / fy;
    T r2 = xo * xo + yo * yo;
    T r4 = r2 * r2;
    T distortion = 1.0 + distorT[0] * r2 + distorT[1] * r4;
    T xd = xo * distortion + (distorT[2] * xo * yo + distorT[2] * xo * yo) +
           distorT[3] * (r2 + xo * xo + xo * xo);
    T yd = yo * distortion + distorT[3] * xo * yo + distorT[3] * xo * yo +
           distorT[2] * (r2 + yo * yo + yo * yo);
    T ud = fx * xd + cx;
    T vd = fy * yd + cy;
    if (T(pd.direction(0)) == T(0.0) && T(pd.direction(1)) == T(0.0)) {
      residuals[0] = ud - T(pd.u);
      residuals[1] = vd - T(pd.v);
    } else {
      residuals[0] = ud - T(pd.u);
      residuals[1] = vd - T(pd.v);
      Eigen::Matrix<T, 2, 2> I =
          Eigen::Matrix<float, 2, 2>::Identity().cast<T>();
      Eigen::Matrix<T, 2, 1> n = pd.direction.cast<T>();
      Eigen::Matrix<T, 1, 2> nt = pd.direction.transpose().cast<T>();
      Eigen::Matrix<T, 2, 2> V = n * nt;
      V = I - V;
      Eigen::Matrix<T, 2, 2> R = Eigen::Matrix<float, 2, 2>::Zero().cast<T>();
      R.coeffRef(0, 0) = residuals[0];
      R.coeffRef(1, 1) = residuals[1];
      R = V * R * V.transpose();
      residuals[0] = R.coeffRef(0, 0);
      residuals[1] = R.coeffRef(1, 1);
    }
    return true;
  }
  static ceres::CostFunction *Create(VPnPData p) {
    return (new ceres::AutoDiffCostFunction<vpnp_calib, 2, 4, 3>(
        new vpnp_calib(p)));
  }

private:
  VPnPData pd;
};

void roughCalib(std::vector<Calibration> &calibs, Vector6d &calib_params,
                double search_resolution, int max_iter) {
  float match_dis = 25;
  Eigen::Vector3d fix_adjust_euler(0, 0, 0);
  for (int n = 0; n < 2; n++)
    for (int round = 0; round < 3; round++) {
      Eigen::Matrix3d rot;
      rot = Eigen::AngleAxisd(calib_params[0], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(calib_params[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(calib_params[2], Eigen::Vector3d::UnitX());
      // std::cout << "init rot" << rot << std::endl;
      float min_cost = 1000;
      for (int iter = 0; iter < max_iter; iter++) {
        Eigen::Vector3d adjust_euler = fix_adjust_euler;
        adjust_euler[round] = fix_adjust_euler[round] +
                              pow(-1, iter) * int(iter / 2) * search_resolution;
        Eigen::Matrix3d adjust_rotation_matrix;
        adjust_rotation_matrix =
            Eigen::AngleAxisd(adjust_euler[0], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(adjust_euler[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(adjust_euler[2], Eigen::Vector3d::UnitX());
        Eigen::Matrix3d test_rot = rot * adjust_rotation_matrix;
        // std::cout << "adjust_rotation_matrix " << adjust_rotation_matrix
        //           << std::endl;
        Eigen::Vector3d test_euler = test_rot.eulerAngles(2, 1, 0);
        // std::cout << "test euler: " << test_euler << std::endl;
        Vector6d test_params;
        // ИСПРАВЛЕНИЕ: Добавляем поиск по трансляции для rough calibration
        // Пробуем разные значения трансляции для лучшего начального приближения
        Eigen::Vector3d test_trans = calib_params.tail<3>();
        if (n == 1 && round == 2) {
          // На втором проходе ищем по трансляции
          float trans_step = 0.1;
          test_trans[round % 3] += (iter % 5 - 2) * trans_step;
        }
        test_params << test_euler[0], test_euler[1], test_euler[2],
            test_trans[0], test_trans[1], test_trans[2];
        std::vector<VPnPData> pnp_list;
        for (size_t i = 0; i < calibs.size(); i++)
          calibs[i].buildVPnp(test_params, match_dis, false,
                              calibs[i].rgb_egde_cloud_,
                              calibs[i].plane_line_cloud_, pnp_list);
        float cost = 0;
        for (size_t i = 0; i < calibs.size(); i++) {
          // ИСПРАВЛЕНИЕ: Защита от деления на ноль и NaN
          size_t plane_size = calibs[i].plane_line_cloud_->size();
          if (plane_size > 0) {
            float diff = static_cast<float>(plane_size) - static_cast<float>(pnp_list.size());
            float normalized_cost = diff / static_cast<float>(plane_size);
            if (std::isfinite(normalized_cost)) {
              cost += normalized_cost;
            }
          }
        }
        std::cout << "n " << n << " round " << round << " iter " << iter
                  << " cost:" << cost << std::endl;
        if (cost < min_cost) {
          std::cout << "Rough calibration min cost:" << cost << std::endl;
          min_cost = cost;
          calib_params[0] = test_params[0];
          calib_params[1] = test_params[1];
          calib_params[2] = test_params[2];
          calibs[0].buildVPnp(calib_params, match_dis, true,
                              calibs[0].rgb_egde_cloud_,
                              calibs[0].plane_line_cloud_, pnp_list);
          // ИСПРАВЛЕНИЕ: Безопасное проецирование в rough calibration
          try {
            cv::Mat projection_img = calibs[0].getProjectionImg(calib_params);
            cv::imshow("Rough Optimization", projection_img);
            cv::waitKey(50);
          } catch (const cv::Exception& e) {
            ROS_WARN_STREAM("Failed to create projection image in rough calibration: " << e.what());
            // Продолжаем без визуализации
          }
        }
      }
    }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "lidarCamCalib");
  ros::NodeHandle nh;
  ros::Rate loop_rate(0.1);

  nh.param<string>("common/image_path", image_path, "");
  nh.param<string>("common/pcd_path", pcd_path, "");
  nh.param<string>("common/result_path", result_path, "");
  nh.param<int>("common/data_num", data_num, 1);
  nh.param<vector<double>>("camera/camera_matrix", camera_matrix,
                           vector<double>());
  nh.param<vector<double>>("camera/dist_coeffs", dist_coeffs, vector<double>());
  nh.param<bool>("calib/use_rough_calib", use_rough_calib, false);
  nh.param<string>("calib/calib_config_file", calib_config_file, "");

  // Отладка загруженных параметров
  ROS_INFO_STREAM("Loaded camera_matrix from ROS params: size=" << camera_matrix.size());
  if (camera_matrix.size() >= 6) {
    ROS_INFO_STREAM("  fx=" << camera_matrix[0] << ", fy=" << camera_matrix[4] 
                     << ", cx=" << camera_matrix[2] << ", cy=" << camera_matrix[5]);
  }
  ROS_INFO_STREAM("Loaded dist_coeffs from ROS params: size=" << dist_coeffs.size());
  if (dist_coeffs.size() > 0) {
    ROS_INFO_STREAM("  First 4 coeffs: [" << dist_coeffs[0] << ", " << dist_coeffs[1] 
                     << ", " << dist_coeffs[2] << ", " << dist_coeffs[3] << "]");
  }

  std::vector<Calibration> calibs;
  for (size_t i = 0; i < data_num; i++) {
    string image_file, pcd_file = "";
    image_file = image_path + "/" + std::to_string(i) + ".bmp";
    pcd_file = pcd_path + "/" + std::to_string(i) + ".pcd";
    Calibration single_calib(image_file, pcd_file, calib_config_file);
    
    // Перезаписываем параметры камеры из ROS параметров
    if (camera_matrix.size() >= 6) {
      single_calib.fx_ = camera_matrix[0];
      single_calib.cx_ = camera_matrix[2];
      single_calib.fy_ = camera_matrix[4];
      single_calib.cy_ = camera_matrix[5];
      ROS_INFO_STREAM("Scene " << i << ": Set camera params: fx=" << single_calib.fx_ 
                       << ", fy=" << single_calib.fy_ << ", cx=" << single_calib.cx_ 
                       << ", cy=" << single_calib.cy_);
    } else {
      ROS_WARN_STREAM("Scene " << i << ": camera_matrix size < 6, using default from config file");
    }
    
    // Определяем, используется ли fisheye модель
    // ИСПРАВЛЕНО: Правильная логика определения модели
    // Fisheye: k1, k2, k3, k4, 0.0 (где p1≈0, p2≈0, k3_standard=0)
    // Стандартная: k1, k2, p1, p2, k3 (где p1 и p2 не равны 0, или k3_standard != 0)
    if (dist_coeffs.size() >= 5) {
      double p1_val = dist_coeffs[2];  // p1 для стандартной модели
      double p2_val = dist_coeffs[3];  // p2 для стандартной модели
      double k3_standard = dist_coeffs[4];  // k3 для стандартной модели
      
      // Если p1 и p2 близки к нулю И k3_standard близок к нулю, то это fisheye
      // Иначе - стандартная модель
      bool p1_p2_zero = (std::abs(p1_val) < 1e-6 && std::abs(p2_val) < 1e-6);
      bool k3_zero = (std::abs(k3_standard) < 1e-6);
      single_calib.use_fisheye_ = (p1_p2_zero && k3_zero);
    } else if (dist_coeffs.size() == 4) {
      single_calib.use_fisheye_ = true;
    } else {
      single_calib.use_fisheye_ = false;
    }
    
    if (single_calib.use_fisheye_) {
      // Для fisheye: k1, k2, k3, k4 (4 коэффициента)
      single_calib.k1_ = dist_coeffs[0];
      single_calib.k2_ = dist_coeffs[1];
      single_calib.k3_ = dist_coeffs[2];  // k3 для fisheye
      single_calib.p1_ = dist_coeffs[3];  // Используем p1_ для хранения k4
      single_calib.p2_ = 0.0;
      ROS_INFO_STREAM("Scene " << i << ": Using FISHEYE distortion model");
    } else {
      // Стандартная модель: k1, k2, p1, p2, k3 (5 коэффициентов)
      single_calib.k1_ = dist_coeffs[0];
      single_calib.k2_ = dist_coeffs[1];
      single_calib.p1_ = dist_coeffs[2];
      single_calib.p2_ = dist_coeffs[3];
      single_calib.k3_ = dist_coeffs[4];
      ROS_INFO_STREAM("Scene " << i << ": Using STANDARD distortion model");
    }
    calibs.push_back(single_calib);
  }

  Eigen::Vector3d init_euler_angle =
      calibs[0].init_rotation_matrix_.eulerAngles(2, 1, 0);
  Eigen::Vector3d init_transation = calibs[0].init_translation_vector_;

  Vector6d calib_params;
  calib_params << init_euler_angle(0), init_euler_angle(1), init_euler_angle(2),
      init_transation(0), init_transation(1), init_transation(2);

  std::vector<PnPData> pnp_list;
  std::vector<VPnPData> vpnp_list;

  ROS_INFO_STREAM("Finish prepare!");
  Eigen::Matrix3d R;
  Eigen::Vector3d T;
  inner << calibs[0].fx_, 0.0, calibs[0].cx_, 0.0, calibs[0].fy_, calibs[0].cy_,
      0.0, 0.0, 1.0;
  distor << calibs[0].k1_, calibs[0].k2_, calibs[0].p1_, calibs[0].p2_;
  R = calibs[0].init_rotation_matrix_;
  T = calibs[0].init_translation_vector_;
  std::cout << "Initial rotation matrix:" << std::endl
            << calibs[0].init_rotation_matrix_ << std::endl;
  std::cout << "Initial translation:"
            << calibs[0].init_translation_vector_.transpose() << std::endl;
  bool use_vpnp = true;
  Eigen::Vector3d euler = R.eulerAngles(2, 1, 0);
  calib_params[0] = euler[0];
  calib_params[1] = euler[1];
  calib_params[2] = euler[2];
  calib_params[3] = T[0];
  calib_params[4] = T[1];
  calib_params[5] = T[2];
  // Сохраняем начальные изображения для всех сцен
  std::string result_dir = result_path;
  size_t last_slash_init = result_dir.find_last_of("/");
  if (last_slash_init != std::string::npos) {
    result_dir = result_dir.substr(0, last_slash_init);
  } else {
    result_dir = ".";
  }
  
  // ИСПРАВЛЕНО: Создаем init изображения с начальной матрицей
  // Если используется rough calibration, создаем init изображения после rough calibration
  if (!use_rough_calib) {
    for (size_t i = 0; i < data_num; i++) {
      cv::Mat init_img = calibs[i].getProjectionImg(calib_params);
      cv::imshow("Initial extrinsic " + std::to_string(i), init_img);
      std::string init_img_path = result_dir + "/init_" + std::to_string(i) + ".png";
      cv::imwrite(init_img_path, init_img);
      ROS_INFO_STREAM("Saved initial projection image " << i << " to: " << init_img_path);
    }
    cv::waitKey(1000);
  } else {
    ROS_INFO_STREAM("Will create init images after rough calibration");
  }
  
  if (use_rough_calib) {
    // ИСПРАВЛЕНИЕ: Увеличиваем параметры rough calibration для лучшего поиска
    // search_resolution: 0.2 -> 0.5 (больший шаг поиска)
    // max_iter: 40 -> 60 (больше итераций)
    roughCalib(calibs, calib_params, DEG2RAD(0.5), 60);
    
    // ИСПРАВЛЕНО: Создаем init изображения после rough calibration
    // (когда уже есть правильная матрица экстринсики)
    ROS_INFO_STREAM("Creating initial projection images after rough calibration...");
    for (size_t i = 0; i < data_num; i++) {
      try {
        cv::Mat init_img = calibs[i].getProjectionImg(calib_params);
        std::string init_img_path = result_dir + "/init_" + std::to_string(i) + ".png";
        cv::imwrite(init_img_path, init_img);
        ROS_INFO_STREAM("Saved initial projection image " << i << " to: " << init_img_path);
      } catch (const cv::Exception& e) {
        ROS_WARN_STREAM("Failed to create init projection image " << i << ": " << e.what());
      }
    }
  }
  
  // ИСПРАВЛЕНИЕ: Безопасное проецирование после rough calibration
  try {
    cv::Mat test_img = calibs[0].getProjectionImg(calib_params);
    cv::imshow("After rough extrinsic", test_img);
    cv::waitKey(1000);
  } catch (const cv::Exception& e) {
    ROS_WARN_STREAM("Failed to create projection image after rough calibration: " << e.what());
    ROS_WARN_STREAM("Continuing with optimization anyway...");
  }
  int iter = 0;
  // Maximum match distance threshold: 15 pixels
  // If initial extrinsic lead to error over 15 pixels, the algorithm will not
  // work
  int dis_threshold = 30;
  bool opt_flag = true;

  // Iteratively reducve the matching distance threshold
  for (dis_threshold = 30; dis_threshold > 10; dis_threshold -= 1) {
    // For each distance, do twice optimization
    for (int cnt = 0; cnt < 2; cnt++) {

      std::vector<std::vector<VPnPData>> vpnp_list_vect;
      int vpnp_size = 0;
      for (size_t i = 0; i < data_num; i++) {
        std::vector<VPnPData> vpnp_list;
        calibs[i].buildVPnp(calib_params, dis_threshold, true,
                            calibs[i].rgb_egde_cloud_,
                            calibs[i].plane_line_cloud_, vpnp_list);
        vpnp_list_vect.push_back(vpnp_list);
        vpnp_size += vpnp_list.size();
      }
      std::cout << "Iteration:" << iter++ << " Dis:" << dis_threshold
                << " pnp size: " << vpnp_size << std::endl;
      cv::Mat projection_img = calibs[0].getProjectionImg(calib_params);
      cv::imshow("Optimization", projection_img);
      cv::waitKey(100);
      Eigen::Vector3d euler_angle(calib_params[0], calib_params[1],
                                  calib_params[2]);
      Eigen::Matrix3d opt_init_R;
      opt_init_R = Eigen::AngleAxisd(euler_angle[0], Eigen::Vector3d::UnitZ()) *
                   Eigen::AngleAxisd(euler_angle[1], Eigen::Vector3d::UnitY()) *
                   Eigen::AngleAxisd(euler_angle[2], Eigen::Vector3d::UnitX());
      Eigen::Quaterniond q(opt_init_R);
      Eigen::Vector3d ori_t = T;
      double ext[7];
      ext[0] = q.x();
      ext[1] = q.y();
      ext[2] = q.z();
      ext[3] = q.w();
      ext[4] = T[0];
      ext[5] = T[1];
      ext[6] = T[2];
      Eigen::Map<Eigen::Quaterniond> m_q = Eigen::Map<Eigen::Quaterniond>(ext);
      Eigen::Map<Eigen::Vector3d> m_t = Eigen::Map<Eigen::Vector3d>(ext + 4);

      ceres::LocalParameterization *q_parameterization =
          new ceres::EigenQuaternionParameterization();
      ceres::Problem problem;

      problem.AddParameterBlock(ext, 4, q_parameterization);
      problem.AddParameterBlock(ext + 4, 3);
      for (size_t i = 0; i < data_num; i++) {
        for (auto val : vpnp_list_vect[i]) {
          ceres::CostFunction *cost_function;
          cost_function = vpnp_calib::Create(val);
          problem.AddResidualBlock(cost_function, NULL, ext, ext + 4);
        }
      }

      ceres::Solver::Options options;
      options.preconditioner_type = ceres::JACOBI;
      options.linear_solver_type = ceres::SPARSE_SCHUR;
      options.minimizer_progress_to_stdout = true;
      options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;

      ceres::Solver::Summary summary;
      ceres::Solve(options, &problem, &summary);
      std::cout << summary.BriefReport() << std::endl;
      Eigen::Matrix3d rot = m_q.toRotationMatrix();
      euler_angle = rot.eulerAngles(2, 1, 0);
      // std::cout << rot << std::endl;
      // std::cout << m_t << std::endl;
      calib_params[0] = euler_angle[0];
      calib_params[1] = euler_angle[1];
      calib_params[2] = euler_angle[2];
      calib_params[3] = m_t(0);
      calib_params[4] = m_t(1);
      calib_params[5] = m_t(2);
      R = rot;
      T[0] = m_t(0);
      T[1] = m_t(1);
      T[2] = m_t(2);
      Eigen::Quaterniond opt_q(R);
      std::cout << "q_dis:" << RAD2DEG(opt_q.angularDistance(q))
                << " ,t_dis:" << (T - ori_t).norm() << std::endl;
      // getchar();
      // if (opt_q.angularDistance(q) < DEG2RAD(0.01) &&
      //     (T - ori_t).norm() < 0.005) {
      //   opt_flag = false;
      // }
      // if (!opt_flag) {
      //   break;
      // }
    }
    if (!opt_flag) {
      break;
    }
  }

  ros::Rate loop(0.5);
  // roughCalib(calibra, calib_params, DEG2RAD(0.01), 20);

  R = Eigen::AngleAxisd(calib_params[0], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(calib_params[1], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(calib_params[2], Eigen::Vector3d::UnitX());
  std::ofstream outfile(result_path);
  for (int i = 0; i < 3; i++) {
    outfile << R(i, 0) << "," << R(i, 1) << "," << R(i, 2) << "," << T[i]
            << std::endl;
  }
  outfile << 0 << "," << 0 << "," << 0 << "," << 1 << std::endl;
  outfile.close();
  
  // Сохраняем оптимизированные изображения для всех сцен
  std::string result_dir_opt = result_path;
  size_t last_slash_opt = result_dir_opt.find_last_of("/");
  if (last_slash_opt != std::string::npos) {
    result_dir_opt = result_dir_opt.substr(0, last_slash_opt);
  } else {
    result_dir_opt = ".";
  }
  
  for (size_t i = 0; i < data_num; i++) {
    cv::Mat opt_img = calibs[i].getProjectionImg(calib_params);
    cv::imshow("Optimization result " + std::to_string(i), opt_img);
    std::string opt_img_path = result_dir_opt + "/opt_" + std::to_string(i) + ".png";
    
    // ОТЛАДКА: Проверяем изображение перед сохранением
    double min_val, max_val;
    cv::minMaxLoc(opt_img, &min_val, &max_val);
    ROS_INFO_STREAM("[DEBUG] Before saving opt_img " << i << ": min=" << min_val << ", max=" << max_val 
                     << ", type=" << opt_img.type() << ", size=" << opt_img.cols << "x" << opt_img.rows);
    
    bool write_success = cv::imwrite(opt_img_path, opt_img);
    if (!write_success) {
      ROS_ERROR_STREAM("Failed to write image to: " << opt_img_path);
    } else {
      ROS_INFO_STREAM("Saved optimized projection image " << i << " to: " << opt_img_path);
      
      // ОТЛАДКА: Проверяем сохраненное изображение
      cv::Mat saved_img = cv::imread(opt_img_path);
      if (!saved_img.empty()) {
        cv::minMaxLoc(saved_img, &min_val, &max_val);
        ROS_INFO_STREAM("[DEBUG] After reading saved image " << i << ": min=" << min_val << ", max=" << max_val);
      } else {
        ROS_ERROR_STREAM("[DEBUG] Failed to read saved image from: " << opt_img_path);
      }
    }
  }
  cv::waitKey(1000);
  Eigen::Matrix3d init_rotation;
  init_rotation << 0, -1.0, 0, 0, 0, -1.0, 1, 0, 0;
  Eigen::Matrix3d adjust_rotation;
  adjust_rotation = init_rotation.inverse() * R;
  Eigen::Vector3d adjust_euler = adjust_rotation.eulerAngles(2, 1, 0);

  // outfile << RAD2DEG(adjust_euler[0]) << "," << RAD2DEG(adjust_euler[1]) <<
  // ","
  //         << RAD2DEG(adjust_euler[2]) << "," << 0 << "," << 0 << "," << 0
  //         << std::endl;
  
  // Публикуем облако точек один раз для визуализации в rviz
    sensor_msgs::PointCloud2 pub_cloud;
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr rgb_cloud(
        new pcl::PointCloud<pcl::PointXYZRGB>);
    calibs[0].colorCloud(calib_params, 5, calibs[0].image_,
                         calibs[0].raw_lidar_cloud_, rgb_cloud);
    pcl::toROSMsg(*rgb_cloud, pub_cloud);
    pub_cloud.header.frame_id = "livox";
    calibs[0].rgb_cloud_pub_.publish(pub_cloud);
  
  ROS_INFO_STREAM("Calibration completed successfully!");
  ROS_INFO_STREAM("Results saved to: " << result_path);
  ROS_INFO_STREAM("Projection images saved: init.png and opt.png");
  
  // Небольшая задержка для публикации в rviz, затем завершаем
  ros::Duration(2.0).sleep();
  
  return 0;
}