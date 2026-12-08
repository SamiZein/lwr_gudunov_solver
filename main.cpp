#include "solver.hpp"
#include <fstream>
#include <cmath>
#include <string>


const int STEPS_SKIPPED_PER_WRITE = 5;


int main(){
    double previous_l1_error = 1;
    std::ofstream out("results/density.csv");
    for (int n = 0; n < 6; n++){
        initialize_road(std::pow(2,n) * 100);
        //std::ofstream out("results/density_" + std::to_string(n) + ".csv");
        for (int i = 0; i < update_amount; i++){
            if (n == 4 && i % STEPS_SKIPPED_PER_WRITE == 0){
                for (int j = 0; j < road_segment_count; j++){
                    out << road_segments[j];
                    if (j < road_segment_count - 1) out << ",";
                }
                out << "\n";
            }
            update();
            if (queue_cleared_time_step == -1 && road_segments[signal_index] == RHO_INITIAL_SCALAR * RHO_MAX){
                queue_cleared_time_step = i;
            }
        }
        std::printf("Queue cleared: %f\n",queue_cleared_time_step*time_step_duration);
        double current_l1_error = l1_error();
        if (n > 0) std::printf("Order: %f\n", log2(previous_l1_error / current_l1_error));
        previous_l1_error = current_l1_error;
    }
    

}