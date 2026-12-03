#include "stdafx.h"

void quickstart(int argc);
void multiple_satellites();
void solarCoordinates();
void read_old_format();
void euler_angles();
void solarFile();

#ifdef SOAP_WITH_QT
int qt_main(int argc, char* argv[]);
#endif

int main(int argc, char *argv[])
{
	//Test::srplibTest();
	//solarCoordinates();
	int res = 0;

	#ifdef SOAP_WITH_QT
		res = qt_main(argc, argv);
	#else
		quickstart(argc);
	#endif
	
	//euler_angles();
	//multiple_satellites();
	return res;
}

#ifdef SOAP_WITH_QT
int qt_main(int argc, char* argv[])
{
	QApplication app(argc, argv);

	MainWindow window;
	window.show();

	return app.exec();
}
#endif // SOAP_WITH_QT


void quickstart(int argc)
{
	std::string input_filename;
	//std::cout << "Enter input parameters filename: ";
	std::cin >> input_filename;
	//input_filename = "/media/alexey/Disk1/asc/solar_pressure/simulations/mm.json";

	if (argc > 1)
	{
		std::vector<std::string> filenames;
		try
	    {
	        if (Input::read_multiple_satellites_filenames(input_filename, filenames))
	        {
	            std::cerr << "\033[31mCouldn't read input file\033[0m\n";
	            return;
	        }
	    }
	    catch (...)
	    {
	        std::cerr << "\033[31mCouldn't read input file\033[0m" << std::endl;
	        return;
	    }
		for (auto fname: filenames)
		{
			Satellite satellite;
			//Satellite* sat = &satellite;
			Time time;
			//Time* time = &t;
			double interval;
			double step;
			double output_step;
			bool screen_check = true;
			
			satellite.set_to_default();
			satellite.resetModes();
			if (Input::read_json_file(fname, &satellite, &time, interval, step, output_step, screen_check))
			{
				//std::cerr << "\033[31m#O_INPUT Smth went wrong while reading file " << input_filename << "\033[0m" << std::endl;
				continue;
			}

			try
			{
				if ((Forces::account_for_solar_pressure || Torques::account_for_solar_pressure) && !satellite.getHdfFile().empty())
		        {
		            SRPManager::initSRPEngine(satellite.getHdfFile());
		            SRPManager::warmupSRP();
		        }
				FullMotionIntegrator fullmotion(&satellite, &time, interval, step, output_step, false, 1e-5, screen_check);
				fullmotion.integrate();

				if (!satellite.getHdfFile().empty())
		        {
		        	SRPManager::shutdown();
		        }
			}
			catch (...)
			{
				continue;
			}
		}
		return;
	}
	else
	{
		Satellite satellite;
		//Satellite* sat = &satellite;
		Time time;
		//Time* time = &t;
		double interval;
		double step;
		double output_step;
		bool screen_check = true;
		
		if (Input::read_json_file(input_filename, &satellite, &time, interval, step, output_step, screen_check))
		{
			//std::cerr << "\033[31m#O_INPUT Smth went wrong while reading file " << input_filename << "\033[0m" << std::endl;
			return;
		}

		try
		{

			if (!satellite.getHdfFile().empty())
	        {
	            SRPManager::initSRPEngine(satellite.getHdfFile());
	            SRPManager::warmupSRP();
	        }
			FullMotionIntegrator fullmotion(&satellite, &time, interval, step, output_step, false, 1e-5, screen_check);
			fullmotion.integrate();

			if (!satellite.getHdfFile().empty())
	        {
	        	SRPManager::shutdown();
	        }
		}
		catch (...)
		{
			return;
		}
		return;
	}
}

void multiple_satellites()
{
	std::string input_filename;
	std::vector<std::string> filenames;

	std::cout << "Enter filename: ";
	std::cin >> input_filename;

	if (Input::read_multiple_satellites_filenames(input_filename, filenames))
	{
		std::cout << "No such filename " << input_filename << std::endl;
		return;
	}

	Satellite satellite;
	Satellite* sat = &satellite;
	Time t;
	Time* time = &t;
	double interval;
	double step;
	double output_step;
	bool screen_check = true;

	for (auto filename : filenames)
	{
		
		if (Input::read_json_file(filename, sat, time, interval, step, output_step, screen_check))
		{
			std::cout << "Smth went wrong while reading file " << input_filename << std::endl;
			return;
		}

		FullMotionIntegrator fullmotion(sat, time, interval, step, output_step, false);
		fullmotion.AttitudeIntegrator::integrate();
		satellite.set_to_default();
		
	}


}

void solarCoordinates()
{
	Time time(2031, 9, 01, 0, 0, 0.0);
	double state[6];
	double lt;

	std::string tlsfilename = "../Files//naif0012.tls";
	std::string ephfilename = "../Files/de440.bsp";

	ConstSpiceChar* tls = tlsfilename.c_str();
	furnsh_c(tls);

	// Ephemeris
	ConstSpiceChar* eph = ephfilename.c_str();
	furnsh_c(eph);

	SpiceDouble et = time.ET();
	spkezr_c("sun", et, "J2000", "NONE", "earth", state, &lt);

	PositionVector sun_pos(std::vector<double>{state[0], state[1], state[2]});
	std::cout << "At time " << time << " geocentric sun_pos:\n" << sun_pos  << " km" << std::endl;
	std::cout << "At time " << time << " normalized geocentric sun_pos:\n" << sun_pos / sun_pos.norm() << std::endl;

	/*
	PositionVector sat_pos({292875.512303868017625, -1555016.957377417711541, -554100.582155641284771});
	
	PositionVector v0({1.0, 0.0, 0.0});
	PositionVector v1 = sun_pos - sat_pos;

	Quaternion q(v0, v1);
	std::cout << "Quaternion positioning Ox to the Sun: " << q << std::endl;

	time = Time(2030, 02, 01, 0, 0, 0.0);
	et = time.ET();
	spkezr_c("sun", et, "J2000", "NONE", "earth", state, &lt);

	sun_pos = PositionVector(std::vector<double>{state[0], state[1], state[2]});
	std::cout << "At time " << time << " geocentric sun_pos:\n" << sun_pos  << " km" << std::endl;
	std::cout << "At time " << time << " normalized geocentric sun_pos:\n" << sun_pos / sun_pos.norm() << std::endl;
	*/
}

void solarFile()
{
	Time time(2030, 01, 01, 0, 0, 0.0);
	double state[6];
	double lt;

	std::string tlsfilename = "../Files//naif0012.tls";
	std::string ephfilename = "../Files/de440.bsp";

	ConstSpiceChar* tls = tlsfilename.c_str();
	furnsh_c(tls);

	// Ephemeris
	ConstSpiceChar* eph = ephfilename.c_str();
	furnsh_c(eph);

	SpiceDouble et = time.ET();
	spkezr_c("sun", et, "J2000", "NONE", "earth", state, &lt);

	double time_step = 1800.0;
	std::ofstream solar("/media/alexey/Disk1/asc/arka/simulation/solar_position.txt");
	if (!solar.is_open())
	{
		std::cout << "Can't create a solar file with such path: " << "/media/alexey/Disk1/asc/arka/simulation/solar_position.txt" << std::endl;
		return;
	}

	for (int i = 0; i < 24720; i++)
	{
		solar << time << '\t' << state[0] << '\t' << state[1] << '\t' << state[2] << std::endl;
		time += time_step;
		et = time.ET();
		spkezr_c("sun", et, "J2000", "NONE", "earth", state, &lt);
	}

	solar.close();
	return;
}

void read_old_format()
{
	std::string filename = "/media/alexey/Disk1/GitHub/Diploma/linux_prjct/mysat_input.txt";

	Satellite satellite;
	Satellite* sat = &satellite;
	Time t;
	Time* time = &t;
	double interval;
	double step;
	double output_step;

	if (Input::read_input_file(filename, sat, time, interval, step, output_step))
	{
		return;
	}
	
	//sat->setNewPolygons();
	const std::string savefile = FILENAMES::ephemeris_filename;
	//Torques::get_thrusters_activation_times();
	//Torques::get_magnets_activation_times();

	FullMotionIntegrator fullmotion(sat, time, interval, step, output_step, false);
	fullmotion.AttitudeIntegrator::integrate(savefile);
	std::cout << *time << '\t' << satellite.getPosition() << std::endl;
}

void euler_angles()
{
	double psi, theta, phi;

	psi = 70.4053;
	theta = -91.3949;
	phi = -126.846;

	Matrix m = Matrix({psi, theta, phi});
	psi *= -1.0; theta *= -1.0; phi *= -1.0;
	Matrix m2 = Matrix({psi, theta, phi});

	std::cout << m << std::endl;
	std::cout << m2 << std::endl;
}