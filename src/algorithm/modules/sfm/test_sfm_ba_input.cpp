#include "sfm_ba_input.h"
#include "../camera/camera_utils.h"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <numeric>
#include <string>

using namespace insight;

struct Digest {
  uint64_t value = 1469598103934665603ULL;
  void number(double number) {
    uint64_t bits;
    std::memcpy(&bits, &number, sizeof(bits));
    for (int byte = 0; byte < 8; ++byte) {
      value ^= (bits >> (byte * 8)) & 255u;
      value *= 1099511628211ULL;
    }
  }
  template<class T> void ints(const std::vector<T>& values) {
    number(values.size());
    for (auto value : values) number(value);
  }
};

uint64_t digest(const sfm::BAInput& ba, const std::vector<int>& images,
                const std::vector<int>& tracks, const std::vector<int>& obs_ids) {
  Digest h;
  h.ints(images); h.ints(tracks); h.ints(obs_ids);
  h.ints(ba.image_camera_index); h.ints(ba.fix_pose); h.ints(ba.fix_point);
  h.ints(ba.fix_intrinsics_flags); h.number(ba.optimize_intrinsics);
  for (const auto& K : ba.cameras) {
    for (double x : {K.fx,K.fy,K.cx,K.cy,K.k1,K.k2,K.k3,K.p1,K.p2}) h.number(x);
  }
  for (const auto& R : ba.poses_R)
    for (int row=0;row<3;++row) for(int col=0;col<3;++col) h.number(R(row,col));
  for (const auto& C : ba.poses_C) for(int k=0;k<3;++k) h.number(C[k]);
  for (const auto& X : ba.points3d) for(int k=0;k<3;++k) h.number(X[k]);
  h.number(ba.observations.size());
  for(const auto& o : ba.observations) {
    h.number(o.image_index); h.number(o.point_index); h.number(o.observation_id);
    h.number(o.u); h.number(o.v); h.number(o.std_sigma_obs_px);
  }
  return h.value;
}

// For the digest, sort fixed tracks within their existing slots and remap
// observation indices. The builder can number anchors in any order.
bool canonicalize_anchor_order(sfm::BAInput& ba, std::vector<int>& tracks) {
  if (ba.points3d.size() != tracks.size() || ba.fix_point.size() != tracks.size())
    return false;

  std::vector<size_t> anchor_slots;
  for (size_t i = 0; i < tracks.size(); ++i) {
    if (ba.fix_point[i])
      anchor_slots.push_back(i);
  }
  auto sorted_anchors = anchor_slots;
  std::sort(sorted_anchors.begin(), sorted_anchors.end(),
            [&](size_t a, size_t b) { return tracks[a] < tracks[b]; });

  const auto original_tracks = tracks;
  const auto original_points = ba.points3d;
  std::vector<size_t> new_point_index(tracks.size());
  std::iota(new_point_index.begin(), new_point_index.end(), size_t{0});
  for (size_t i = 0; i < anchor_slots.size(); ++i) {
    const size_t from = sorted_anchors[i];
    const size_t to = anchor_slots[i];
    tracks[to] = original_tracks[from];
    ba.points3d[to] = original_points[from];
    new_point_index[from] = to;
  }
  for (auto& obs : ba.observations) {
    if (obs.point_index < 0 || static_cast<size_t>(obs.point_index) >= tracks.size())
      return false;
    obs.point_index = static_cast<int>(new_point_index[obs.point_index]);
  }
  return true;
}

int main() {
  constexpr int n_images=18;
  sfm::TrackStore store; store.set_num_images(n_images);
  std::vector<Eigen::Matrix3d> R(n_images,Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> C(n_images);
  std::vector<bool> registered(n_images,true), stable(n_images,true);
  std::vector<int> camera_index(n_images);
  std::vector<camera::Intrinsics> cameras(2);
  for(int c=0;c<2;++c) {
    auto& K=cameras[c]; K.fx=800+20*c; K.fy=810+20*c;
    K.cx=600; K.cy=400; K.width=1200; K.height=800; K.k1=-0.02;
  }
  for(int im=0;im<n_images;++im) {
    C[im]=Eigen::Vector3d(0.15*im,0.03*(im%3),0.0);
    registered[im]=(im%5!=4); camera_index[im]=im%2;
  }
  for(int t=0;t<200;++t) {
    const Eigen::Vector3f X(0.03f*(t%23),0.05f*(t%17),8.0f+0.1f*(t%31));
    int tid=store.add_track(X.x(),X.y(),X.z());
    if(t%9!=0) store.set_track_xyz(tid,X.x(),X.y(),X.z());
    store.set_track_skip_ba(tid,t%11==0);
    for(int im=0;im<n_images;++im) {
      if((t+im)%3==0 || (t%13==0 && im>2)) continue;
      const auto p=X.cast<double>()-C[im]; double xd,yd;
      const auto& K=cameras[camera_index[im]];
      camera::apply_distortion(p.x()/p.z(),p.y()/p.z(),K,&xd,&yd);
      int oid=store.add_observation(tid,im,t*100+im,
          static_cast<float>(K.fx*xd+K.cx+((t+im)%7)*0.15),
          static_cast<float>(K.fy*yd+K.cy),static_cast<float>((t+im)%9));
      if((t+im)%19==0) store.mark_observation_deleted_restorable(oid);
    }
    if(t%17==0) store.mark_track_deleted(tid);
  }
  // Captured from the original builders before lookup/storage optimizations.
  // The batch-neighbor case hashes anchors in canonical track-ID order.
  // Local/skipped builders freeze kFixIntrAll, whose mask now includes k4.
  const uint64_t expected[] = {2700244904986614809ULL,4448178850500621002ULL,2582926908237289368ULL,
      2700244904986614809ULL,2829330057845976852ULL,11101893675452009406ULL,
      9173738971240187650ULL};
  int case_index=0;
  auto check=[&](const std::string& name,const sfm::BAInput& ba,const std::vector<int>& images,
                 const std::vector<int>& tracks,const std::vector<int>& obs) {
    const uint64_t actual = digest(ba, images, tracks, obs);
    const uint64_t expected_digest = expected[case_index++];
    if (actual != expected_digest) {
      std::cerr << name << ": BA input digest " << actual << ", expected " << expected_digest << '\n';
      return false;
    }
    std::cout << name << ' ' << actual << '\n';
    return true;
  };
  for(int cap : {0,2,8,12}) {
    sfm::BAInput ba; std::vector<int> images,tracks,obs;
    int skip2=0,skipgrid=0;
    const std::vector<int> subset={17,5,1,3,8,9};
    if(!sfm::build_ba_input_from_store(store,R,C,registered,camera_index,cameras,
        cap==2?&subset:nullptr,&images,&ba,&tracks,&stable,0.001,cap,&skip2,&skipgrid,&obs) ||
       !check("global-"+std::to_string(cap),ba,images,tracks,obs)) return 1;
    for(size_t i=0;i<obs.size();++i) {
      sfm::Observation original; store.get_obs(obs[i],&original);
      const auto& o=ba.observations[i];
      if(store.obs_track_id(obs[i])!=tracks[o.point_index] || original.image_index!=images[o.image_index] ||
          o.observation_id!=obs[i] || o.u!=original.u || o.v!=original.v) return 1;
    }
  }
  // These tracks are outside the local window. Local results must not depend on
  // the size of the global store, and builders should not allocate maps for them.
  for (int t=0;t<100000;++t) store.add_track(0,0,0);
  {
    sfm::BAInput ba; std::vector<int> images,tracks;
    if(!sfm::build_ba_input_colmap_local(store,R,C,registered,camera_index,cameras,{16},4,8,
         &images,&ba,&tracks) || !check("local-colmap",ba,images,tracks,{})) return 1;
  }
  {
    sfm::BAInput ba; std::vector<int> images,tracks;
    if(!sfm::build_ba_input_batch_neighbor(store,R,C,registered,camera_index,cameras,{16},{1,2,3},4,8,
         &images,&ba,&tracks)) return 1;
    if (!canonicalize_anchor_order(ba, tracks)) {
      std::cerr << "local: invalid BA point mapping\n";
      return 1;
    }
    if (!check("local", ba, images, tracks, {})) return 1;
  }
  {
    sfm::BAInput ba; std::vector<int> images,tracks;
    if(!sfm::build_ba_input_skipped_tracks_fixed_pose(store,R,C,registered,camera_index,cameras,
        &ba,&images,&tracks) || !check("skipped",ba,images,tracks,{})) return 1;
  }
  return 0;
}
