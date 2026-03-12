#pragma once
#include <string>
#include <vector>
#include "rpc/msgpack.hpp"


struct AirInfo
{
	double                   Humidity;
	double                   Pressure;
	double                   Temperature;

	std::string getString()
	{
		std::string str = "";
		str += "Humidity:" + std::to_string(Humidity) + "\n";
		str += "Pressure:" + std::to_string(Pressure) + "\n";
		str += "Temperature:" + std::to_string(Temperature) + "\n";
		return str;
	}

	MSGPACK_DEFINE(Humidity, Pressure, Temperature); // or MSGPACK_DEFINE_MAP
};

struct TransformResult
{
	std::string 			 TransformMatrix;//4*4�ı任����һ����4����֮���Զ��ŷָ���ÿ��֮��ֺŷָ�
	double                   Scale;//����ϵ��

	std::string getString()
	{
		std::string str = "";
		str += "TransformMatrix:" + TransformMatrix + "\n";
		str += "Scale:" + std::to_string(Scale) + "\n";
		return str;
	}

	//���ַ����н����õ�4*4�ı任����
	std::vector<std::vector<double>> getMatrix()
	{
		std::vector<std::vector<double>> emptyVec;
		if (TransformMatrix.empty())return emptyVec;

		int rows = 4;
		int cols = 4;
		std::vector<std::vector<double>> arr(rows, std::vector<double>(cols));

		auto rowStrVEc = split(TransformMatrix, ';');
		if (rowStrVEc.size() != 4)return emptyVec;
		for (int row = 0;row < rowStrVEc.size();row++)
		{
			auto colStrVec = split(rowStrVEc.at(row), ',');
			if (colStrVec.size() != 4)return emptyVec;
			for (int col = 0;col < rowStrVEc.size();col++)
			{
				try {
					arr[row][col] = std::stod(colStrVec[col]);
				}
				catch (const std::invalid_argument& e) {
					//std::cout << "Exception caught: " << e.what() << std::endl;
					return emptyVec;
				}

			}
		}


		return arr;
	}

	std::vector<std::string> split(std::string strtem, char a)
	{
		std::vector<std::string> strvec;

		std::string::size_type pos1, pos2;
		pos2 = strtem.find(a);
		pos1 = 0;
		while (std::string::npos != pos2)
		{
			if (!strtem.substr(pos1, pos2 - pos1).empty())
			{
				strvec.push_back(strtem.substr(pos1, pos2 - pos1));
			}

			pos1 = pos2 + 1;
			pos2 = strtem.find(a, pos1);
		}
		if (!strtem.substr(pos1).empty())
			strvec.push_back(strtem.substr(pos1));
		return strvec;
	}

	MSGPACK_DEFINE(TransformMatrix, Scale); // or MSGPACK_DEFINE_MAP
};


struct RpcPoint
{
	std::string 		     Name;//����
	double                   X;
	double                   Y;
	double                   Z;


	std::string getString()
	{
		std::string str = Name + ":(" + std::to_string(X) + ","
			+ std::to_string(Y) + ","
			+ std::to_string(Z) + ")";
		return str;
	}

	MSGPACK_DEFINE(Name, X, Y, Z); // or MSGPACK_DEFINE_MAP
};
