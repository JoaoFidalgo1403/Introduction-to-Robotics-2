#include <rrt_planner/rrt_planner.h>

namespace rrt_planner {

    RRTPlanner::RRTPlanner(costmap_2d::Costmap2DROS *costmap, 
            const rrt_params& params) : params_(params), collision_dect_(costmap) {

        costmap_ = costmap->getCostmap();
        map_width_  = costmap_->getSizeInMetersX();
        map_height_ = costmap_->getSizeInMetersY();

        random_double_x.setRange(-map_width_, map_width_);
        random_double_y.setRange(-map_height_, map_height_);

        nodes_.reserve(params_.max_num_nodes);
    }

    bool RRTPlanner::planPath() {
        // Clear everything before planning
        nodes_.clear();

        // Start Node
        createNewNode(start_, -1);

        double *p_rand, *p_new;
        Node nearest_node;

        for (unsigned int k = 1; k <= params_.max_num_nodes; k++) {
            p_rand = sampleRandomPoint();
            nearest_node = nodes_[getNearestNodeId(p_rand)];
            p_new = extendTree(nearest_node.pos, p_rand); // New point and node candidate

            if (!collision_dect_.obstacleBetween(nearest_node.pos, p_new)) {
                createNewNode(p_new, nearest_node.node_id);
                ROS_INFO("Created new node at (%f, %f)", p_new[0], p_new[1]);
            } else {
                ROS_WARN("Collision detected between (%f, %f) and (%f, %f)", 
                    nearest_node.pos[0], nearest_node.pos[1], p_new[0], p_new[1]);
                continue;
            }

            if (k > params_.min_num_nodes) {
                double dist_to_goal = computeDistance(p_new, goal_);
                ROS_INFO("Distance to goal: %f", dist_to_goal);
                if (dist_to_goal <= params_.goal_tolerance) {
                    return true;
                }
            }
        }

        return false;
    }

    int RRTPlanner::getNearestNodeId(const double *point) {
        double min_dist = std::numeric_limits<double>::max();
        int nearest_id = -1;
        for (size_t i = 0; i < nodes_.size(); ++i) {
            double dist = computeDistance(point, nodes_[i].pos);
            if (dist < min_dist) {
                min_dist = dist;
                nearest_id = i;
            }
        }
        return nearest_id;
    }

    void RRTPlanner::createNewNode(const double* pos, int parent_node_id) {
        Node new_node;
        new_node.node_id = nodes_.size();
        new_node.parent_id = parent_node_id;
        new_node.pos[0] = pos[0];
        new_node.pos[1] = pos[1];
        nodes_.emplace_back(new_node);
    }

    double* RRTPlanner::sampleRandomPoint() {
        rand_point_[0] = random_double_x.generate();
        rand_point_[1] = random_double_y.generate();
        return rand_point_;
    }

    double* RRTPlanner::extendTree(const double* point_nearest, const double* point_rand) {
        double theta = atan2(point_rand[1] - point_nearest[1], point_rand[0] - point_nearest[0]);
        candidate_point_[0] = point_nearest[0] + params_.step * cos(theta);
        candidate_point_[1] = point_nearest[1] + params_.step * sin(theta);
        return candidate_point_;
    }

    const std::vector<Node>& RRTPlanner::getTree() {
        return nodes_;
    }

    void RRTPlanner::setStart(double *start) {
        start_[0] = start[0];
        start_[1] = start[1];
    }

    void RRTPlanner::setGoal(double *goal) {
        goal_[0] = goal[0];
        goal_[1] = goal[1];
    }

};
