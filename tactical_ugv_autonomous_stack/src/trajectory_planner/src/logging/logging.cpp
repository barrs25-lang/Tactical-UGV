// Simulation environment for the DARPA Tactical Mapping Project
// Author: Julius Allen Marshall
// Date Created: December 6th, 2021
// Last Modified: December 6th, 2021
// Contact: mjulius@vt.edu

// File Decscription ####################################################################################
// This source file starts the simulated environment.
// End File Decscription ################################################################################

// Custom header files
#include "logging.h"
#include <cstdlib>

auto logger_time_start = std::chrono::high_resolution_clock::now();

// LOGGER constructor opens all log files. If a log fails to open, the program will reply to any call 
// to write to that log with an error.
LOGGER::LOGGER()
{


};

LOGGER::~LOGGER()
{

	if (message_of.is_open())
	{
		message_of.close();
	}
	
};

int LOGGER::openLogFile(const string& file_name)
{

  	// Per-run folder from the launch file (UGV_LOG_DIR); falls back to the shared
	// Diagnostic_Logs/ folder when the binary is run by hand.
	const char* env_log_dir = std::getenv("UGV_LOG_DIR");
	const string log_dir = (env_log_dir && *env_log_dir) ? env_log_dir : "../../Diagnostic_Logs";
	const string log_path = log_dir + "/Dgnstc_" + file_name + "_Log.txt";
	message_of.open(log_path);

	if (!message_of) 
	{
		cout << "Unable to open file: " + log_path << endl;
		message_of_status = 0;
	}
	else
	{
		message_of_status = 1;
	}

}

// 1 pointer to a character and 1 double implies you wish to write down a system message with a timestamp
int LOGGER::writeToLog(const string& message, bool end_line)
{

	auto end_time = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> timeElapsed = end_time - logger_time_start;

	int status = 0;

	if (message_of_status)
	{
		if (end_line)
		{
			message_of << message << std::endl;
		}
		else
		{
			message_of << message;
		}
		status = 1;
	}
	else
	{
		status = 0;
	}

	return status;

}

// 1 pointer to a character and 1 double implies you wish to write down a system message with a timestamp
int LOGGER::writeToLog(const string& message)
{

	auto end_time = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> timeElapsed = end_time - logger_time_start;

	int status = 0;

	if (message_of_status)
	{
		message_of << "TIME: " << setprecision(4) << timeElapsed.count();
		message_of << " - SYSTEM: " << message << std::endl;

		status = 1;
	}
	else
	{
		status = 0;
	}

	return status;

}