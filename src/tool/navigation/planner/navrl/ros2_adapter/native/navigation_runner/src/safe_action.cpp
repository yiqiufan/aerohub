// Derived from NavRL 3725bcc2e7c1be4ecf1455d922299ae85042603a.
// Copyright (c) 2025 Zhefan Xu. MIT license: LICENSE.upstream.
// Project-maintained native implementation; see provenance.json and README.md.
/*
	FILE: safeAction.cpp
	--------------------------------------
	safe action header file
*/
#include <navigation_runner/safeAction.h>
#include <navigation_runner/response_plane.hpp>
#include <navigation_runner/safety_profile.hpp>
#include <navigation_runner/response_trajectory.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <iomanip>

namespace navigationRunner{
    // A tighter certificate when a circumsphere overlaps but the actual enclosing
    // AABB does not. For constant velocities, require separation from one supporting
    // plane for the entire horizon. The full box stays on its opposite side.
    static bool boxSupportPlane(const Vector3 & agent,double clearance,const Vector3 & center,
                                const Vector3 & half_size,const Vector3 & obstacle_velocity,
                                double horizon,Plane & plane) {
        Vector3 closest;
        for (int axis=0;axis<3;++axis) {
            closest[axis]=std::clamp(agent[axis],center[axis]-half_size[axis],center[axis]+half_size[axis]);
        }
        const Vector3 delta=agent-closest;
        const double distance=abs(delta);
        if (!std::isfinite(distance) || distance<=clearance) {return false;}
        plane.normal=delta/distance;
        plane.point=obstacle_velocity+plane.normal*((clearance-distance)/horizon);
        return true;
    }

    safeAction::safeAction() : Node("safe_action_node"){
        this->ns_ = "safe_action";
		this->hint_ = "[safeAction]";
		this->initParam();
        world_frame_=declare_parameter<std::string>("world_frame","map");

		// publisher
		this->staticObsVisPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(this->ns_ + "/safe_action_static_obstacles", 10);
		this->dynObsVisPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(this->ns_ + "/safe_action_dynamic_obstacles", 10);

		// timer
		this->staticObsVisTimer_ = this->create_wall_timer(50ms, std::bind(&safeAction::staticObsVisCallback, this));
		this->dynObsVisTimer_ = this->create_wall_timer(50ms, std::bind(&safeAction::dynObsVisCallback, this));

		// server
		this->getSafeActionServer_ = this->create_service<navigation_runner::srv::GetSafeAction>(this->ns_ + "/get_safe_action", std::bind(&safeAction::getSafeAction, this, std::placeholders::_1, std::placeholders::_2));
        // Status-bearing native endpoint. The legacy endpoint remains for source comparison only.
        checkedServer_ = create_service<navigation_runner::srv::GetSafeActionChecked>(
            ns_ + "/get_checked_action",
            [this](const std::shared_ptr<navigation_runner::srv::GetSafeActionChecked::Request> input,
                   std::shared_ptr<navigation_runner::srv::GetSafeActionChecked::Response> output) {
                auto request = std::make_shared<navigation_runner::srv::GetSafeAction::Request>();
                request->agent_position = input->agent_position;
                request->agent_velocity = input->agent_velocity;
                request->agent_size = input->agent_size;
                request->obs_position = input->obs_position;
                request->obs_velocity = input->obs_velocity;
                request->obs_size = input->obs_size;
                request->laser_points = input->laser_points;
                request->laser_range = input->laser_range;
                request->laser_res = input->laser_res;
                request->max_velocity = input->max_velocity;
                request->rl_velocity = input->rl_velocity;
                auto response = std::make_shared<navigation_runner::srv::GetSafeAction::Response>();
                output->success = solve(request, response, input.get());
                if (output->success) {
                    output->safe_action = response->safe_action;
                } else {
                    output->error_code = "INVALID_OR_INFEASIBLE";
                    output->message = last_error_;
                    // Default zero fields are not a valid command when success=false.
                }
            });

    }

	void safeAction::initParam(){
		responseTime_=declare_parameter<double>("static_response_time",0.0);
        responseTrajectory_=declare_parameter<bool>("static_response_trajectory",false);
        const auto profile=declare_parameter<std::string>("safety_profile","native_geometry");
        validateSafetyProfile(profile,responseTime_,responseTrajectory_);
        measuredVelocity_=profile!="native_geometry";
        RCLCPP_INFO(get_logger(),"NAVRL_SAFETY_PROFILE %s (native geometry variant; no upstream parity claim)",profile.c_str());
		// prediction horizon
		this->declare_parameter<double>("time_horizon", 1.0);
		this->get_parameter("time_horizon", this->timeHorizon_);
		cout << this->hint_ << ": Prediction time horizon is set to: " << this->timeHorizon_ << endl;

		// time step
		this->declare_parameter<double>("time_step", 0.05);
		this->get_parameter("time_step", this->timeStep_);
		cout << this->hint_ << ": Time step is set to " << this->timeStep_ << endl;

		// minimum height
		this->declare_parameter<double>("min_height", 0.05);
		this->get_parameter("min_height", this->minHeight_);
		cout << this->hint_ << ": Min height is set to " << this->minHeight_ << endl;

		// maximum height
		this->declare_parameter<double>("max_height", 0.05);
		this->get_parameter("max_height", this->maxHeight_);
		cout << this->hint_ << ": Max height is set to " << this->maxHeight_ << endl;

		// safety distance
		this->declare_parameter<double>("safety_distance", 0.05);
		this->get_parameter("safety_distance", this->safetyDist_);
		cout << this->hint_ << ": Safety distance is set to " << this->safetyDist_ << endl;
        this->declare_parameter<bool>("use_safety_in_static", true);
        this->get_parameter("use_safety_in_static", this->useSafetyInStatic_);
        if (!std::isfinite(timeHorizon_) || timeHorizon_ <= 0 ||
            !std::isfinite(timeStep_) || timeStep_ <= 0 ||
            !std::isfinite(minHeight_) || !std::isfinite(maxHeight_) || minHeight_ >= maxHeight_ ||
            !std::isfinite(safetyDist_) || safetyDist_ < 0) {
            throw std::invalid_argument("invalid safe-action timing, height or clearance configuration");
        }
	}

	Plane safeAction::getORCAPlane(const Vector3& agentPos, const Vector3& agentVel, double agentRadius,
						      const Vector3& obsPos, const Vector3& obsVel, double obsRadius, bool useCircle, bool& inVO){
        inVO = false;
        const Vector3 relativePosition = obsPos - agentPos;
        const Vector3 relativeVelocity = agentVel - obsVel;
        const double distSq = absSq(relativePosition);
        const double combinedRadius = agentRadius + obsRadius;
        const double combinedRadiusSq = sqr(combinedRadius);
        const double inverseHorizon = 1.0 / timeHorizon_;
        Plane plane;
        Vector3 u;
        if (distSq > combinedRadiusSq) {
            const Vector3 w = relativeVelocity - inverseHorizon * relativePosition;
            const double wLengthSq = absSq(w);
            const double dot = w * relativePosition;
            if (dot < 0 && dot * dot > combinedRadiusSq * wLengthSq) {
                const double length = std::sqrt(wLengthSq);
                plane.normal = w / length;  // dot<0 guarantees nonzero w.
                u = (combinedRadius * inverseHorizon - length) * plane.normal;
            } else {
                const double a = distSq;
                const double b = relativePosition * relativeVelocity;
                const double c = absSq(relativeVelocity) -
                    absSq(cross(relativePosition, relativeVelocity)) / (distSq - combinedRadiusSq);
                const double discriminant = std::max(0.0, b*b - a*c);
                const double t = (b + std::sqrt(discriminant)) / a;
                const Vector3 coneW = relativeVelocity - t * relativePosition;
                const double length = abs(coneW);
                if (length > 1e-12) {
                    plane.normal = coneW / length;
                } else {
                    // On the cone axis every lateral direction is equivalent.
                    // Pick a deterministic perpendicular, not a zero-vector normalization.
                    const Vector3 axis = std::hypot(relativePosition[0], relativePosition[1]) > 1e-12 ?
                        Vector3(0, 0, 1) : Vector3(1, 0, 0);
                    plane.normal = normalize(cross(relativePosition, axis));
                }
                u = (combinedRadius * t - length) * plane.normal;
            }
        } else {
            // The caller rejects initially overlapping geometry: constant velocity
            // avoidance cannot certify clearance which is already violated.
            plane.normal = Vector3(1, 0, 0);
            u = Vector3(std::numeric_limits<double>::quiet_NaN(), 0, 0);
        }

		plane.point = agentVel + 1.0f * u;
		return plane;
	}

	bool safeAction::getSafeAction(const std::shared_ptr<navigation_runner::srv::GetSafeAction::Request> req,
							       const std::shared_ptr<navigation_runner::srv::GetSafeAction::Response> res){
        return solve(req,res,nullptr); // Explicit legacy reference endpoint only.
    }

    bool safeAction::solve(const std::shared_ptr<navigation_runner::srv::GetSafeAction::Request> req,
                          const std::shared_ptr<navigation_runner::srv::GetSafeAction::Response> res,
                          const navigation_runner::srv::GetSafeActionChecked::Request * geometry) {
        last_error_.clear();
        const auto reject = [&](const std::string & reason="INVALID_INPUT_OR_INFEASIBLE") {
            last_error_=reason;
            res->safe_action.x = res->safe_action.y = res->safe_action.z =
                std::numeric_limits<double>::quiet_NaN();
            return false;
        };
        const auto finite3 = [](const auto & v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        };
        if (!finite3(req->agent_position) || !finite3(req->agent_velocity) ||
            !finite3(req->rl_velocity) || !std::isfinite(req->max_velocity) || req->max_velocity <= 0 ||
            !std::isfinite(req->agent_size) || req->agent_size <= 0 ||
            !std::isfinite(req->laser_range) || req->laser_range <= 0 ||
            !std::isfinite(req->laser_res) || req->laser_res <= 0 ||
            req->obs_position.size() != req->obs_velocity.size() ||
            req->obs_position.size() != req->obs_size.size() || req->laser_points.size() % 3 != 0) {
            return reject();
        }
        // Outside the configured flight envelope requires explicit recovery, not a claimed safe velocity.
        if (req->agent_position.z < minHeight_ || req->agent_position.z > maxHeight_) {return reject("OUTSIDE_HEIGHT_ENVELOPE");}
        for (size_t i = 0; i < req->obs_position.size(); ++i) {
            const auto & size = req->obs_size[i];
            if (!finite3(req->obs_position[i]) || !finite3(req->obs_velocity[i]) || !finite3(size) ||
                size.x <= 0 || size.y <= 0 || size.z <= 0) {return reject();}
        }
        for (double v : req->laser_points) {if (!std::isfinite(v)) {return reject();}}
        staticBoxSizes_.clear();dynBoxSizes_.clear();
		this->staticObsPosVec_.clear();
		this->staticObsSizeVec_.clear();
		this->dynObsPosVec_.clear();
		this->dynObsSizeVec_.clear();


		// Load position
		Vector3 agentPos = Vector3(req->agent_position.x, req->agent_position.y, req->agent_position.z);

		// Preserve the upstream preferred-velocity construction by default. Using
        // measured velocity is a decision change, selected only by an experiment.
        Vector3 agentVel = measuredVelocity_ ?
            Vector3(req->agent_velocity.x,req->agent_velocity.y,req->agent_velocity.z) :
            Vector3(req->rl_velocity.x,req->rl_velocity.y,req->rl_velocity.z);

		// Load prefered velocity
		Vector3 preferredVel = Vector3(req->rl_velocity.x, req->rl_velocity.y, req->rl_velocity.z);

		// Agent size
		double agentRadius = req->agent_size;

		// init new velocity
		Vector3 safeVel = preferredVel;

		// maximum velocity
		double maxVel = req->max_velocity;

		// ORCA planes
		std::vector<Plane> orcaPlane;
        std::vector<std::pair<size_t, Plane>> staticBrakingBranches;
        if (geometry) {
            // Full occupied volume for the same map epoch. The policy's sparse
            // ray representation is unchanged and is not a volume certificate.
            if (!finite3(geometry->static_lower) || !finite3(geometry->static_upper) ||
                geometry->occupied_lower.size()!=geometry->occupied_upper.size()) {
                return reject("INVALID_STATIC_GEOMETRY");
            }
            const double clearance=agentRadius+safetyDist_;
            const double lower[3]={geometry->static_lower.x,geometry->static_lower.y,geometry->static_lower.z};
            const double upper[3]={geometry->static_upper.x,geometry->static_upper.y,geometry->static_upper.z};
            for(int a=0;a<3;++a) {
                if (lower[a]>=upper[a] || agentPos[a]-clearance<lower[a] || agentPos[a]+clearance>upper[a]) {
                    return reject("STATIC_GEOMETRY_UNAVAILABLE");
                }
                // Keep the entire ideal swept sphere in the immutable ROI;
                // outside is unavailable, never implicitly free.
                Plane lo,hi;lo.normal[a]=1.;hi.normal[a]=-1.;
                lo.point[a]=(lower[a]+clearance-agentPos[a])/timeHorizon_;
                hi.point[a]=(upper[a]-clearance-agentPos[a])/timeHorizon_;
                orcaPlane.push_back(lo);orcaPlane.push_back(hi);
            }
            for(size_t i=0;i<geometry->occupied_lower.size();++i) {
                const auto & lo=geometry->occupied_lower[i];const auto & hi=geometry->occupied_upper[i];
                if (!finite3(lo) || !finite3(hi) || lo.x>=hi.x || lo.y>=hi.y || lo.z>=hi.z ||
                    lo.x<lower[0] || lo.y<lower[1] || lo.z<lower[2] ||
                    hi.x>upper[0] || hi.y>upper[1] || hi.z>upper[2]) return reject("INVALID_STATIC_GEOMETRY");
                const Vector3 center((lo.x+hi.x)/2.,(lo.y+hi.y)/2.,(lo.z+hi.z)/2.);
                const Vector3 half((hi.x-lo.x)/2.,(hi.y-lo.y)/2.,(hi.z-lo.z)/2.);
                Plane support;
                if (!boxSupportPlane(agentPos,clearance,center,half,Vector3(),timeHorizon_,support)) {
                    return reject("STATIC_OCCUPIED_VOLUME_CLEARANCE_VIOLATION");
                }
                orcaPlane.push_back(support);
            }
        }


        // Conservative circumsphere of each box, avoiding gaps between stacked cubes.
        for (size_t i=0; i<req->obs_position.size(); ++i) {
            const auto & p = req->obs_position[i];
            const auto & v = req->obs_velocity[i];
            const auto & size = req->obs_size[i];
            Vector3 obsPos(p.x, p.y, p.z), obsVel(v.x, v.y, v.z);
            const double radius = std::hypot(std::hypot(size.x, size.y), size.z) / 2.0;
            Plane plane;
            const bool box_fallback=abs(obsPos-agentPos)<=agentRadius+safetyDist_+radius;
            if (box_fallback) {
                if (!boxSupportPlane(agentPos,agentRadius+safetyDist_,obsPos,
                    Vector3(size.x/2.0,size.y/2.0,size.z/2.0),obsVel,timeHorizon_,plane)) {
                    return reject("DYNAMIC_BOX_CLEARANCE_VIOLATION");
                }
            } else {
                bool inVO=false;
                plane=getORCAPlane(agentPos,agentVel,agentRadius+safetyDist_,obsPos,obsVel,radius,true,inVO);
            }
            orcaPlane.push_back(plane);
            dynBoxSizes_.push_back(box_fallback?Vector3(size.x,size.y,size.z):Vector3());
            dynObsPosVec_.push_back(obsPos);
            dynObsSizeVec_.push_back(radius);
        }

		// static obstacles
		std::vector<Eigen::Vector3d> staticPoints;

		int numsLaser = req->laser_points.size()/3;
		for (int i=0; i<numsLaser; ++i){
			Vector3 laserStop = Vector3(req->laser_points[3*i+0], req->laser_points[3*i+1], req->laser_points[3*i+2]);
			Vector3 obsPos = laserStop;

			// for clustering
			// Max-range endpoints represent no hit, not obstacle surfaces.
            if (abs(obsPos-agentPos) < req->laser_range - 1e-6) {
                staticPoints.push_back(Eigen::Vector3d(obsPos[0], obsPos[1], obsPos[2]));
            }
		}


		const size_t responseBegin=orcaPlane.size();
        // Certify finite-response constraints in the same LP. Do not modify
        // or rescale its certified result in the Adapter or Behavior.
        if (useSafetyInStatic_ && responseTime_>0) {
            for (const auto & point:staticPoints) {
                Plane response;
                if (!responsePlane(agentPos,agentVel,Vector3(point[0],point[1],point[2]),
                                   agentRadius+safetyDist_,responseTime_,response)) {
                    return reject("STATIC_RETURN_CLEARANCE_VIOLATION");
                }
                orcaPlane.push_back(response);
            }
        }

        const size_t responseEnd=orcaPlane.size();
		// clustering static obstacles
		std::vector<std::vector<Eigen::Vector3d>> clusters;
		this->getClusters(staticPoints, clusters);
		for (int i=0; useSafetyInStatic_ && i<int(clusters.size()); ++i){
			double minX = clusters[i][0](0);
			double maxX = clusters[i][0](0);
			double minY = clusters[i][0](1);
			double maxY = clusters[i][0](1);
			double minZ = clusters[i][0](2);
			double maxZ = clusters[i][0](2);
			for (int n=0; n<int(clusters[i].size()); ++n){
				if (minX > clusters[i][n](0)){
					minX = clusters[i][n](0);
				}
				if (maxX < clusters[i][n](0)){
					maxX = clusters[i][n](0);
				}
				if (minY > clusters[i][n](1)){
					minY = clusters[i][n](1);
				}
				if (maxY < clusters[i][n](1)){
					maxY = clusters[i][n](1);
				}
				if (minZ > clusters[i][n](2)){
					minZ = clusters[i][n](2);
				}
				if (maxZ < clusters[i][n](2)){
					maxZ = clusters[i][n](2);
				}
			}

			Eigen::Vector3d center ((minX + maxX)/2., (minY + maxY)/2., (minZ + maxZ)/2.);

			// calculate radius
			double maxDist = 0;
			for (int n=0; n<int(clusters[i].size()); ++n){
				Eigen::Vector3d diff = clusters[i][n] - center;

				if (diff.norm() > maxDist){
					maxDist = diff.norm();
				}
			}
            // Enclose every cluster point without shifting its center away from the vehicle.
            const double obsRadius = maxDist;
            Vector3 obsPos(center(0), center(1), center(2));
            Vector3 obsVel(0, 0, 0);
            Plane plane;
            const bool box_fallback=abs(obsPos-agentPos)<=agentRadius+safetyDist_+obsRadius;
            const Vector3 box_size(maxX-minX,maxY-minY,maxZ-minZ);
            if (box_fallback) {
                if (!boxSupportPlane(agentPos,agentRadius+safetyDist_,obsPos,box_size/2.0,
                                     obsVel,timeHorizon_,plane)) {
                    // DBSCAN connectivity does not make the empty space between
                    // returns solid. Split an overlapping proxy, retaining every
                    // measured point inside one of the resulting complete boxes.
                    // A genuinely close return still rejects, even at a singleton.
                    std::function<bool(std::vector<Eigen::Vector3d>)> append_boxes;
                    append_boxes = [&](std::vector<Eigen::Vector3d> points) {
                        Eigen::Vector3d lo=points.front(),hi=points.front();
                        for (const auto & p:points) {lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
                        const auto c=(lo+hi)/2.0;
                        const auto extent=(hi-lo).eval();
                        const Vector3 center(c[0],c[1],c[2]);
                        const Vector3 size(extent[0],extent[1],extent[2]);
                        Plane support;
                        if (boxSupportPlane(agentPos,agentRadius+safetyDist_,center,size/2.0,
                                            obsVel,timeHorizon_,support)) {
                            orcaPlane.push_back(support);
                            staticBoxSizes_.push_back(size);
                            staticObsPosVec_.push_back(center);
                            staticObsSizeVec_.push_back(abs(size)/2.0);
                            return true;
                        }
                        if (points.size()==1) return false;
                        Eigen::Index axis;extent.maxCoeff(&axis);
                        std::sort(points.begin(),points.end(),[axis](const auto & a,const auto & b) {
                            return a[axis]<b[axis];
                        });
                        const auto middle=points.begin()+points.size()/2;
                        return append_boxes(std::vector<Eigen::Vector3d>(points.begin(),middle)) &&
                               append_boxes(std::vector<Eigen::Vector3d>(middle,points.end()));
                    };
                    if (!append_boxes(clusters[i])) return reject("STATIC_RETURN_CLEARANCE_VIOLATION");
                    continue;
                }
            } else {
                bool inVO=false;
                plane=getORCAPlane(agentPos,agentVel,agentRadius+safetyDist_,obsPos,obsVel,obsRadius,true,inVO);
                // Select another supporting plane of the same static velocity
                // obstacle; this reference is not a substituted measured velocity.
                bool brakingInVO=false;
                staticBrakingBranches.emplace_back(orcaPlane.size(),
                    getORCAPlane(agentPos,Vector3(),agentRadius+safetyDist_,obsPos,obsVel,obsRadius,true,brakingInVO));
            }
            orcaPlane.push_back(plane);
            staticBoxSizes_.push_back(box_fallback?box_size:Vector3());

			this->staticObsPosVec_.push_back(obsPos);
			this->staticObsSizeVec_.push_back(obsRadius);
		}


        // Always enforce the speed sphere and both predictive height half-spaces,
        // including when no obstacle triggered an ORCA correction.
        Plane lower, upper;
        lower.normal = Vector3(0, 0, 1);
        lower.point = Vector3(0, 0, (minHeight_ - agentPos[2]) / timeHorizon_);
        upper.normal = Vector3(0, 0, -1);
        upper.point = Vector3(0, 0, (maxHeight_ - agentPos[2]) / timeHorizon_);
        orcaPlane.push_back(lower);
        orcaPlane.push_back(upper);
        for (const auto & plane : orcaPlane) {
            for (int axis=0; axis<3; ++axis) {
                if (!std::isfinite(plane.point[axis]) || !std::isfinite(plane.normal[axis])) {return reject();}
            }
        }
        bool trajectorySelected=false;
        const auto trajectoryClear=[&](const Vector3 &command) {
            for (const auto &point:staticPoints)
                if (!responseTrajectoryClear(agentPos,agentVel,command,
                        Vector3(point[0],point[1],point[2]),agentRadius+safetyDist_,
                        responseTime_,timeHorizon_)) return false;
            return true;
        };
        // Experimental opt-in: accept the original ORCA solution only if its
        // complete finite-response trajectory clears every actual return.
        // Otherwise retain the unchanged radial-response LP fallback below.
        if (responseTrajectory_ && responseEnd>responseBegin) {
            auto candidatePlanes=orcaPlane;
            candidatePlanes.erase(candidatePlanes.begin()+responseBegin,candidatePlanes.begin()+responseEnd);
            Vector3 candidate;
            const auto failure=linearProgram3(candidatePlanes,maxVel,preferredVel,false,candidate);
            if (failure<candidatePlanes.size()) linearProgram4(candidatePlanes,failure,maxVel,candidate);
            bool valid=std::isfinite(abs(candidate)) && abs(candidate)<=maxVel+1e-6;
            for (const auto &plane:candidatePlanes)
                valid=valid && (plane.point-candidate)*plane.normal<=1e-6;
            if (valid && trajectoryClear(candidate)) {
                orcaPlane=std::move(candidatePlanes);
                for (auto &branch:staticBrakingBranches) branch.first-=responseEnd-responseBegin;
                trajectorySelected=true;
            }
        }
        const size_t planeFail = linearProgram3(orcaPlane, maxVel, preferredVel, false, safeVel);
        if (planeFail < orcaPlane.size()) {
            linearProgram4(orcaPlane, planeFail, maxVel, safeVel);
        }
        // Different tangent branches can contradict response half-spaces even
        // though a braking velocity is geometrically safe. Try the static
        // cutoff-sphere branch only; dynamic, response and box planes stay exact.
        const auto certified = [&](const std::vector<Plane> & planes) {
            if (!std::isfinite(safeVel[0]) || !std::isfinite(safeVel[1]) ||
                !std::isfinite(safeVel[2]) || abs(safeVel)>maxVel+1e-6) return false;
            for (const auto & p:planes)
                if ((p.point-safeVel)*p.normal>1e-6) return false;
            return true;
        };
        if (responseTime_>0 && !certified(orcaPlane) && !staticBrakingBranches.empty()) {
            for (const auto & branch:staticBrakingBranches) orcaPlane[branch.first]=branch.second;
            const size_t failure=linearProgram3(orcaPlane,maxVel,preferredVel,false,safeVel);
            if (failure<orcaPlane.size()) linearProgram4(orcaPlane,failure,maxVel,safeVel);
        }
        // LP4 may relax infeasible obstacle planes. Never label that output safe.
        for (int axis=0; axis<3; ++axis) {
            if (!std::isfinite(safeVel[axis])) {return reject();}
        }
        if (abs(safeVel) > maxVel + 1e-6) {return reject();}
        // The executor checks the squared norm strictly. sqrt can round an
        // outside value (e.g. 1 + one ULP) back onto the boundary. Correct only
        // numerical overshoot before certifying every obstacle/height plane;
        // consumers must never rescale an already certified action.
        const auto preciseSpeedSquare = [&]() {
            long double value=0;
            for (int axis=0; axis<3; ++axis) {
                const long double component=safeVel[axis];
                value+=component*component;
            }
            return value;
        };
        const long double speedLimitSquare=static_cast<long double>(maxVel)*maxVel;
        const long double speedSquare = preciseSpeedSquare();
        if (speedSquare > speedLimitSquare) {
            safeVel = safeVel * (std::nextafter(maxVel, 0.0) / static_cast<double>(std::sqrt(speedSquare)));
            // Multiplication can round a component back outwards. Move each
            // component one representable step inward, then certify again.
            for (int axis=0; axis<3; ++axis) {
                safeVel[axis] = std::nextafter(safeVel[axis], 0.0);
            }
        }
        if (preciseSpeedSquare() > speedLimitSquare) {return reject("SPEED_SPHERE_ROUNDING");}
        for (const auto & plane : orcaPlane) {
            if ((plane.point - safeVel) * plane.normal > 1e-6) {
                std::ostringstream trace;trace<<std::setprecision(17);
                trace<<"{\"speed_limit\":"<<maxVel<<",\"response_planes\":"
                     <<((useSafetyInStatic_ && responseTime_>0)?staticPoints.size():0)
                     <<",\"planes\":[";
                for (size_t i=0;i<orcaPlane.size();++i) {
                    if (i) trace<<",";
                    const auto & p=orcaPlane[i];
                    trace<<"["<<p.point[0]<<","<<p.point[1]<<","<<p.point[2]<<","
                         <<p.normal[0]<<","<<p.normal[1]<<","<<p.normal[2]<<"]";
                }
                trace<<"]}";
                RCLCPP_WARN(get_logger(),"NAVRL_UNCERTIFIED_PLANES %s",trace.str().c_str());
                return reject("UNCERTIFIED_ORCA_PLANE residual="+std::to_string((plane.point-safeVel)*plane.normal)+" total_planes="+std::to_string(orcaPlane.size()));
            }
        }

        if (trajectorySelected && !trajectoryClear(safeVel)) return reject("UNCERTIFIED_RESPONSE_TRAJECTORY");

		res->safe_action.x = safeVel[0];
		res->safe_action.y = safeVel[1];
		res->safe_action.z = safeVel[2];
		return true;
	}

	void safeAction::getClusters(const std::vector<Eigen::Vector3d>& points, std::vector<std::vector<Eigen::Vector3d>>& clusters){
		if (points.size() != 0){
			std::vector<onboardDetector::Point> pointsDB;
			for (int i=0; i<int(points.size()); ++i){
				Eigen::Vector3d p = points[i];
				onboardDetector::Point pDB;
				pDB.x = p(0);
				pDB.y = p(1);
				pDB.z = p(2);
				pDB.clusterID = -1;
				pointsDB.push_back(pDB);
			}
			this->dbCluster_.reset(new onboardDetector::DBSCAN (2, 0.2, pointsDB));
			// DBSCAN clustering
			this->dbCluster_->run();

			// get the cluster data with bounding boxes
			// iterate through all the clustered points and find number of clusters
			int clusterNum = 0;
			for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
				onboardDetector::Point pDB = this->dbCluster_->m_points[i];
				if (pDB.clusterID > clusterNum){
					clusterNum = pDB.clusterID;
				}
			}

			clusters.clear();
			clusters.resize(clusterNum);
			for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
				onboardDetector::Point pDB = this->dbCluster_->m_points[i];
				if (pDB.clusterID > 0){
					Eigen::Vector3d p;
					p(0) = pDB.x;
					p(1) = pDB.y;
					p(2) = pDB.z;
					clusters[pDB.clusterID-1].push_back(p);
				} else {
                    // DBSCAN noise is a measured surface return too. Sparse
                    // rays must not disappear from the safety constraints.
                    clusters.push_back({Eigen::Vector3d(pDB.x,pDB.y,pDB.z)});
                }
			}
		}
	}
	void safeAction::staticObsVisCallback(){
		visualization_msgs::msg::MarkerArray obsMsg;
		for (int i=0; i<int(this->staticObsPosVec_.size()); ++i){
			visualization_msgs::msg::Marker obsMarker;
			obsMarker.header.frame_id = world_frame_;
			obsMarker.header.stamp = this->get_clock()->now();
			obsMarker.ns = "safe_action_static_obs";
			obsMarker.id = i;
			obsMarker.type = visualization_msgs::msg::Marker::SPHERE;
			obsMarker.action = visualization_msgs::msg::Marker::ADD;

			obsMarker.pose.position.x = this->staticObsPosVec_[i][0];
			obsMarker.pose.position.y = this->staticObsPosVec_[i][1];
			obsMarker.pose.position.z = this->staticObsPosVec_[i][2];


			obsMarker.scale.x = 2.0 * this->staticObsSizeVec_[i];  // Diameter (2 * radius)
			obsMarker.scale.y = 2.0 * this->staticObsSizeVec_[i];
			obsMarker.scale.z = 2.0 * this->staticObsSizeVec_[i];
            if (absSq(staticBoxSizes_[i])>0) {
                obsMarker.type=visualization_msgs::msg::Marker::CUBE;
                obsMarker.scale.x=std::max(.01,staticBoxSizes_[i][0]);
                obsMarker.scale.y=std::max(.01,staticBoxSizes_[i][1]);
                obsMarker.scale.z=std::max(.01,staticBoxSizes_[i][2]);
            }

			obsMarker.color.r = 1.0;
			obsMarker.color.g = 0.0;
			obsMarker.color.b = 1.0;
			obsMarker.color.a = 0.7;
			obsMarker.lifetime = rclcpp::Duration::from_seconds(0.1);

			obsMsg.markers.push_back(obsMarker);

		}
		this->staticObsVisPub_->publish(obsMsg);
	}

	void safeAction::dynObsVisCallback(){
		visualization_msgs::msg::MarkerArray obsMsg;

		for (int i=0; i<int(this->dynObsPosVec_.size()); ++i){
			visualization_msgs::msg::Marker obsMarker;
			obsMarker.header.frame_id = world_frame_;
			obsMarker.header.stamp = this->get_clock()->now();
			obsMarker.ns = "safe_action_dyn_obs";
			obsMarker.id = i;
			obsMarker.type = visualization_msgs::msg::Marker::SPHERE;
			obsMarker.action = visualization_msgs::msg::Marker::ADD;

			obsMarker.pose.position.x = this->dynObsPosVec_[i][0];
			obsMarker.pose.position.y = this->dynObsPosVec_[i][1];
			obsMarker.pose.position.z = this->dynObsPosVec_[i][2];


			obsMarker.scale.x = 2.0 * this->dynObsSizeVec_[i];  // Diameter (2 * radius)
			obsMarker.scale.y = 2.0 * this->dynObsSizeVec_[i];
			obsMarker.scale.z = 2.0 * this->dynObsSizeVec_[i];
            if (absSq(dynBoxSizes_[i])>0) {
                obsMarker.type=visualization_msgs::msg::Marker::CUBE;
                obsMarker.scale.x=std::max(.01,dynBoxSizes_[i][0]);
                obsMarker.scale.y=std::max(.01,dynBoxSizes_[i][1]);
                obsMarker.scale.z=std::max(.01,dynBoxSizes_[i][2]);
            }

			obsMarker.color.r = 0.0;
			obsMarker.color.g = 0.0;
			obsMarker.color.b = 1.0;
			obsMarker.color.a = 0.7;
			obsMarker.lifetime = rclcpp::Duration::from_seconds(0.1);

			obsMsg.markers.push_back(obsMarker);

		}
		this->dynObsVisPub_->publish(obsMsg);
	}
}