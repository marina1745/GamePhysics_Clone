#ifndef DIFFUSIONSIMULATOR_h
#define DIFFUSIONSIMULATOR_h

#include "Simulator.h"
#include "vectorbase.h"
#include <wrl/def.h>

//impement your own grid class for saving grid data
#define DEFAULT_M 16
#define DEFAULT_N 16
class Grid {
public:
	// Construtors
	Grid();
	Grid(int height, int width);
	bool isBorderCell(int index);
	float getTemperatureAt(int index);
	void setTemperatureAt(int index, float value);
	int getSizeOfGrid();
	int getIndexOf(int x, int y);
	int getWidth();
	int getHeight();
	
	void fillWithRandomValues(std::mt19937 eng);


private:
	// Attributes
	int height, width;
	vector<float> temps;
};



class DiffusionSimulator:public Simulator{
public:
	// Construtors
	DiffusionSimulator();
	~DiffusionSimulator();
	// Functions
	const char * getTestCasesStr();
	void initUI(DrawingUtilitiesClass * DUC);
	void reset();
	void drawFrame(ID3D11DeviceContext* pd3dImmediateContext);
	void notifyCaseChanged(int testCase);
	void simulateTimestep(float timeStep);
	void externalForcesCalculations(float timeElapsed) {};
	void onClick(int x, int y);
	void onMouse(int x, int y);
	// Specific Functions
	void drawObjects();
	Grid* diffuseTemperatureExplicit(float timeStep);
	void diffuseTemperatureImplicit(float timeStep);

private:
	// Attributes
	Vec3  m_vfMovableObjectPos;
	Vec3  m_vfMovableObjectFinalPos;
	Vec3  m_vfRotate;
	Point2D m_mouse;
	Point2D m_trackmouse;
	Point2D m_oldtrackmouse;
	Grid *T=nullptr; //save results of every time step
	float m_SphereSize=0.05, m_drawStepSize = 0.048;
	Vec3 m_startPosition;
	void DiffusionSimulator::initializeStuff();
	void initDrawingVariables();
	int m_m=DEFAULT_M, m_n=DEFAULT_N;
	std::mt19937 eng;
	float m_alpha=0.9f;

};

#endif