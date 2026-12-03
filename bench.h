#pragma once

struct Bench
{
	std::string attitude = "";
	std::map<std::string, bool> write = {
		{ "init", false },
		{ "rotate", false },
		{ "compute", false },
		{ "postprocess", false },
		{ "right_side", false },
		{ "non_sun", false }
	};
	bool rotate = false;
	double factor = 1.0;
	bool make_verdict = false;
	bool just_first_iteration = false;
	bool first_iteration = false;
	bool extrapolate = false;

	int forces_calculated = 0;

	double solar_angle_limit = 0.0;
	std::array<double, 3> prev_direction = {0.0, 0.0, 0.0};
};

inline Bench bench;