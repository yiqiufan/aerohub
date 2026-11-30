// Native Humble port derived from SJTU-ViSYS-team/Avoid-MPC
// baseline 04717780ba6f2a0d5f4daaec4d75290e29d627a8; MIT, see LICENSE.
#ifndef KD_TREE_TWO_H
#define KD_TREE_TWO_H
#include "nanoflann_two.hpp"

#include "avoid_mpc/points.hpp"



#include <algorithm>
#include <cmath>
#include <array>
#include <limits>

template <typename T> struct PointCloudTwo {

    std::vector<avoid_mpc::PointXYZ> pts;

    // Must return the number of data points
    inline size_t kdtree_get_point_count() const {
        return pts.size();
    }

    // Returns the distance between the vector "p1[0:size-1]" and the data point
    // with index "idx_p2" stored in the class:
    inline T kdtree_distance(const T *p1, const size_t idx_p2,
                             size_t /*size*/) const {
        const T d0 = p1[0] - pts[idx_p2].x;
        const T d1 = p1[1] - pts[idx_p2].y;
        const T d2 = p1[2] - pts[idx_p2].z;
        return d0 * d0 + d1 * d1 + d2 * d2;
    }

    // Returns the dim'th component of the idx'th point in the class:
    // Since this is inlined and the "dim" argument is typically an immediate
    // value, the
    //  "if/else's" are actually solved at compile time.
    inline T kdtree_get_pt(const size_t idx, int dim) const {
        if (dim == 0)
            return pts[idx].x;
        else if (dim == 1)
            return pts[idx].y;
        else
            return pts[idx].z;
    }

    // Optional bounding-box computation: return false to default to a standard
    // bbox computation loop.
    //   Return true if the BBOX was already computed by the class and returned
    //   in "bb" so it can be avoided to redo it again. Look at bb.size() to
    //   find out the expected dimensionality (e.g. 2 or 3 for point clouds)
    template <class BBOX> bool kdtree_get_bbox(BBOX & /*bb*/) const {
        return false;
    }
};

template <typename num_t> class KDTreeTwo {
public:
    std::vector<avoid_mpc::PointXYZ> closest_pts;
    std::vector<num_t> squared_distances;
    std::vector<int> indices;
    std::vector<int> colors;
    typedef nanoflann::KDTreeSingleIndexAdaptor<
        nanoflann::L2_Simple_Adaptor<num_t, PointCloudTwo<num_t>>,
        PointCloudTwo<num_t>, 3 /* dim */
        >
        my_kd_tree_t;

    KDTreeTwo(int leaf_size=10)
        : cloud(),
          index(3, cloud,
                nanoflann::KDTreeSingleIndexAdaptorParams(leaf_size /* max leaf */)) {
        for (int i = 0; i < 3; i++) {
            int randomColor = rand() % 256;
            colors.push_back(randomColor);
        }
    };

    void
    InitializeNew(avoid_mpc::PointCloud<avoid_mpc::PointXYZ>::Ptr const &xyz_cloud_new) {
        Initialize(xyz_cloud_new, true);
    }

    void AddToKDTree(avoid_mpc::PointCloud<avoid_mpc::PointXYZ>::Ptr const &xyz_cloud_new) {
        Initialize(xyz_cloud_new, false);
    }

    void Clear() {
        cloud.pts.clear();
    }

    void Initialize(avoid_mpc::PointCloud<avoid_mpc::PointXYZ>::Ptr const &xyz_cloud_new,
                    bool clear) {
        using namespace std;
        using namespace nanoflann;
        if (clear) {
            cloud.pts.clear();
        }

        // Make a PointCloud from a pcl pointcloud
        size_t num_points = xyz_cloud_new->points.size();
        for (size_t i = 0; i < num_points; i++) {
            if (std::isfinite(xyz_cloud_new->points[i].x) && std::isfinite(xyz_cloud_new->points[i].y) && std::isfinite(xyz_cloud_new->points[i].z)) {
                cloud.pts.push_back(xyz_cloud_new->points[i]);
            }
        }

        // construct a kd-tree index:
        index.buildIndex();
        lower_.fill(std::numeric_limits<num_t>::infinity());
        upper_.fill(-std::numeric_limits<num_t>::infinity());
        for(const auto &p:cloud.pts){
            const num_t xyz[3]={p.x,p.y,p.z};
            for(int d=0;d<3;++d){lower_[d]=std::min(lower_[d],xyz[d]);upper_[d]=std::max(upper_[d],xyz[d]);}
        }
    }

    void SearchForNearest(num_t x, num_t y, num_t z, int n) {
        closest_pts.clear();
        squared_distances.clear();
        indices.clear();
        if (!cloud.pts.empty() && n > 0) {
            num_t query_pt[3] = {x, y, z};
            size_t *ret_index = new size_t[n];
            num_t *out_dist_sqr = new num_t[n];
            nanoflann::KNNResultSet<num_t> resultSet(n);
            resultSet.init(&ret_index[0], &out_dist_sqr[0]);
            index.findNeighbors(resultSet, &query_pt[0]);
            int num_results = 0;
            if (cloud.pts.size() < n) {
                num_results = cloud.pts.size();
            } else {
                num_results = n;
            }
            for (size_t i = 0; i < num_results; i++) {
                closest_pts.push_back(cloud.pts[ret_index[i]]);
                squared_distances.push_back(out_dist_sqr[i]);
                indices.push_back(ret_index[i]);
            }
            delete[] ret_index;
            delete[] out_dist_sqr;
        }
    }
    // Scalar query preserves the same exact KNN search without result vectors.
    num_t NearestDistanceSquared(num_t x,num_t y,num_t z) {
        if(cloud.pts.empty())return std::numeric_limits<num_t>::max();
        const num_t query[3]={x,y,z};size_t index_out=0;
        num_t distance=std::numeric_limits<num_t>::max();
        nanoflann::KNNResultSet<num_t> result(1);
        result.init(&index_out,&distance);
        index.findNeighbors(result,query);
        return distance;
    }
    num_t LowerBoundSquared(num_t x,num_t y,num_t z)const {
        if(cloud.pts.empty())return std::numeric_limits<num_t>::infinity();
        const num_t xyz[3]={x,y,z};num_t distance=0;
        for(int d=0;d<3;++d){num_t delta=std::max({lower_[d]-xyz[d],num_t(0),xyz[d]-upper_[d]});distance+=delta*delta;}
        return distance;
    }
    PointCloudTwo<num_t> const &GetPointCloud() {
        return cloud;
    }
    std::vector<int> const &GetColors() {
        return colors;
    }

private:
    std::array<num_t,3> lower_,upper_;
    PointCloudTwo<num_t> cloud;
    my_kd_tree_t index;
};
#endif