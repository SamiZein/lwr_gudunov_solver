#include <cmath>
#include <vector>

const double ROAD_LENGTH = 50;
const double TOTAL_TIME = 100;

double time_step_duration = .1;
double road_segment_length = .1;

int update_amount = 1000;
int road_segment_count = 500;
int signal_index = road_segment_count / 2;
const double V_MAX = 1.0;
const double RHO_MAX = 1.0;
const double RHO_CRITICAL = .5 * RHO_MAX;

const double RHO_INITIAL_SCALAR = .2;
const double SIGNAL_PERIOD = 100.0;
const double RED_GREEN_RATIO = .3;
const double CFL = 0.9;

double time_elapsed = 0.0;

int queue_cleared_time_step = -1;

std::vector<double> road_segments;

void initialize_road(int N){
    time_elapsed = 100;
    road_segments.clear();
    road_segment_count = N;
    road_segment_length = ROAD_LENGTH / road_segment_count;
    time_step_duration = CFL * road_segment_length / V_MAX;
    update_amount = TOTAL_TIME / time_step_duration;
    signal_index = road_segment_count / 2;
    
    for (int i = 0; i < road_segment_count; i++){
        road_segments.push_back(RHO_MAX * RHO_INITIAL_SCALAR);
    }
    
    return;
}



double flux(double rho) {
    return V_MAX * rho * (1 - (rho / RHO_MAX));
}

double interface_flux(double rho_left, double rho_right){
    if (rho_left == rho_right) return flux(rho_left);
    if (rho_left < rho_right){
        //shock forms
        double shock_speed = (flux(rho_right) - flux(rho_left))/(rho_right - rho_left);
        return shock_speed < 0 ? flux(rho_right) : flux(rho_left);
    }
    else if (rho_left > rho_right){
        //fan forms
        if (rho_right > RHO_CRITICAL){
            //whole wedge on left of discontinuity
            return flux(rho_right);
        }
        else if (rho_left < RHO_CRITICAL){
            // whole wedge on right of discontinuity
            return flux(rho_left);
        }
        return flux(RHO_CRITICAL);
    }
    return flux(RHO_CRITICAL);
}

void update(){
    std::vector<double> road_segments_changes(road_segment_count, 0.0);
    for (int i = 1; i < road_segment_count - 1; i++){
        double segment_flux = interface_flux(road_segments[i - 1], road_segments[i]) - interface_flux(road_segments[i], road_segments[i + 1]);
        road_segments_changes[i] = segment_flux * time_step_duration / road_segment_length;
    }
    if (std::fmod(time_elapsed, SIGNAL_PERIOD) < SIGNAL_PERIOD * RED_GREEN_RATIO){
        double segment_flux = interface_flux(road_segments[signal_index - 2], road_segments[signal_index-1]);
        road_segments_changes[signal_index - 1] = segment_flux * time_step_duration / road_segment_length;
        segment_flux = -interface_flux(road_segments[signal_index], road_segments[signal_index + 1]);
        road_segments_changes[signal_index] = segment_flux * time_step_duration / road_segment_length;
    }

    for (int i = 1; i < road_segment_count - 1; i++){
        road_segments[i] += road_segments_changes[i];
    }

    time_elapsed += time_step_duration;
}


double l1_error(){
    double error = 0;
    double end_time = time_step_duration * update_amount;
    double green_start_time = SIGNAL_PERIOD * RED_GREEN_RATIO;
    double tau = end_time - green_start_time;
    double shock_position = V_MAX * (1 - 2 * RHO_INITIAL_SCALAR) * tau -
                            2 * RHO_INITIAL_SCALAR * V_MAX * green_start_time *
                            (std::sqrt(tau) / 
                            std::sqrt((RHO_INITIAL_SCALAR * green_start_time) / 
                            (1 - RHO_INITIAL_SCALAR)));
    for (int i = 0; i < road_segment_count; i++){
        double road_position = (i * (road_segment_length)) - .5 * road_segment_length * (road_segment_count - 1);
        double exact_density;
        if (road_position < shock_position || road_position > V_MAX * (tau)){
            exact_density = RHO_INITIAL_SCALAR * RHO_MAX;
        } else{
            exact_density = RHO_MAX * ((V_MAX * tau - road_position) / (2 * V_MAX * tau));
        }
        error += std::abs(exact_density - road_segments[i]) * road_segment_length;
    }
    return error;
}