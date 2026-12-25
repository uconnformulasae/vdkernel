#include <fstream>
#include <iostream>
#include <vector>

#include "rapidcsv/rapidcsv.hpp"
#include "argparse/argparse.hpp"
#include "config.hpp"
#include "sim.hpp"


int main(int argc, char *argv[]) {
    argparse::ArgumentParser program("vd-kernel");    
    
    program.add_argument("config")
        .required()
        .help("specify the config file.");

    program.add_argument("input")
        .required()
        .help("specify the input file.");

    program.add_argument("output")
        .required()
        .help("specify the output file.");

    program.add_argument("--drive-from-torque")
        .default_value(false)
        .implicit_value(true);
    
    program.add_argument("--enable-launch-control")
        .default_value(false)
        .implicit_value(true);

    program.add_argument("--corrected-current-limiter")
        .default_value(false)
        .implicit_value(true);
    
    program.add_argument("--disable-resolver-compensator")
        .default_value(false)
        .implicit_value(true);

    program.add_argument("--step-time")
        .scan<'g', double>()
        .default_value(0.0001)
        .help("simulator step time");

    program.add_argument("--stop-time")
        .scan<'g', double>()
        .default_value(7.0)
        .help("simulator stop time");
    
    try {
        program.parse_args(argc, argv);
    }
    catch (const std::exception& err) {
        std::cerr << err.what() << std::endl;
        std::cerr << program;
        return 1;
    }

    auto config_file = program.get<std::string>("config");
    auto input_file = program.get<std::string>("input");
    auto output_file = program.get<std::string>("output");

    auto vehicle = load_vehicle(config_file);

    rapidcsv::Document doc(input_file);

    const size_t throttle_pct_idx = doc.GetColumnIdx("Throttle_Pos (%)");
    const size_t iq_current_idx = doc.GetColumnIdx("Iq_Feedback (A)");
    const size_t log_row_count = doc.GetRowCount();
    std::vector<InputEntry> entries(log_row_count);

    for (size_t i = 0; i < log_row_count; i++) {
        entries[i] = InputEntry{
            .throttle_pct = doc.GetCell<float>(throttle_pct_idx, i),
            .iq_current = doc.GetCell<float>(iq_current_idx, i),
            .mu_scale = 1
        };
    }

    auto options = ReplayOptions {
        .drive_from_torque = program.get<bool>("--drive-from-torque"),
        .enable_launch_control = program.get<bool>("--enable-launch-control"),
        .corrected_current_limiter = program.get<bool>("--corrected-current-limiter"),
        .enable_resolver_compensator = !program.get<bool>("--disable-resolver-compensator"),
        .step_time = program.get<double>("--step-time"),
        .stop_time = program.get<double>("--stop-time"),
    };

    auto input = ReplayInput{
        .options = options,
        .entries = entries
    };

    auto replay_output = replay_log(
        vehicle,
        input
    );

    std::ofstream output(output_file);

    output << "t,a_body,v_body,x_body,T_driver,T_ff,T_pi,T_controller,T_motor,Fx_axle,Fz_Axle,kappa,RPM_true,RPM_log,P_electrical\n";

    for (const auto& output_entry : replay_output.entries) {
        output << output_entry.t << ",";
        output << output_entry.a_body << ",";
        output << output_entry.v_body << ",";
        output << output_entry.x_body << ",";
        output << output_entry.T_driver << ",";
        output << output_entry.T_ff << ",";
        output << output_entry.T_pi << ",";
        output << output_entry.T_controller << ",";
        output << output_entry.T_motor << ",";
        output << output_entry.Fx_axle << ",";
        output << output_entry.Fz_axle << ",";
        output << output_entry.tire_kappa << ",";
        output << output_entry.RPM_actual << ",";
        output << output_entry.RPM_lagged << ",";
        output << output_entry.P_electrical << "\n";
    }
    
    std::cout << "75m time: " << replay_output.t_75m << "\n";
    std::cout << "peak slip: " << replay_output.peak_kappa*100.0f << "%\n";

    return 0;
}