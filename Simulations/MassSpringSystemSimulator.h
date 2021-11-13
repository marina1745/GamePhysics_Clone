#ifndef MASSSPRINGSYSTEMSIMULATOR_h
#define MASSSPRINGSYSTEMSIMULATOR_h
#include "Simulator.h"

// Do Not Change
#define EULER 0
#define LEAPFROG 1
#define MIDPOINT 2
// Do Not Change

using namespace std;
struct Masspoint {
	
	Vec3 position;
	Vec3 velocity;
	bool isFixed;
	Vec3 accelaration = Vec3(0, 0, 0);
	Vec3 forces = Vec3(0, 0, 0);
	Vec3 oldPos;
};
struct Spring
{
	int m1;
	int m2;
	float initialLength;
	float damping;
	
};

class MassSpringSystemSimulator:public Simulator{
public:
	// Construtors
	MassSpringSystemSimulator();
	
	// UI Functions
	const char * getTestCasesStr();
	void initUI(DrawingUtilitiesClass * DUC);
	void reset();
	void drawFrame(ID3D11DeviceContext* pd3dImmediateContext);
	void notifyCaseChanged(int testCase);
	void externalForcesCalculations(float timeElapsed);
	void simulateTimestep(float timeStep);
	void onClick(int x, int y);
	void onMouse(int x, int y);

	// Specific Functions
	void setMass(float mass);
	void setStiffness(float stiffness);
	void setDampingFactor(float damping);
	int addMassPoint(Vec3 position, Vec3 Velocity, bool isFixed);
	void addSpring(int masspoint1, int masspoint2, float initialLength);
	int getNumberOfMassPoints();
	int getNumberOfSprings();
	Vec3 getPositionOfMassPoint(int index);
	Vec3 getVelocityOfMassPoint(int index);
	void applyExternalForce(Vec3 force);
	void applyHookesLaw();
	void doMidpointStep(float timeStep);
	void initDemo1To3();
	void  setTimeStep(float * timeStep);
	
	// Do Not Change
	void setIntegrator(int integrator) {
		m_iIntegrator = integrator;
	}

private:
	// Data Attributes
	float m_fMass;
	float m_fStiffness;
	float m_fDamping;
	int m_iIntegrator;
	int m_iTestCase;
	bool m_affectAllPoints =true;
	float m_wallDistanceFromZero = 0.5f;
	Vec3 m_gravity;
	Mat4 m_worldMat = XMMatrixIdentity();

	

	// UI Attributes
	vector<Vec3> m_externalForce;
	vector<Vec3> m_newPos;
	Point2D m_mouse;
	Point2D m_trackmouse;
	Point2D m_oldtrackmouse;

	//own attributes
	vector<Spring> springs;
	vector<Masspoint> masspoints;
	float* m_timeStep;
	float m_Spheresize = 0.02f;
	float m_springInitialLength = 0.3f;
	bool m_useGravity = false;
	int m_currentIntegrator_Dem4 = 0;
	Mat4 m_worldViewInv;
	bool m_surroundWithWalls = false;

	void performDemo1();
	void doEulerStep(float timeStep);
	void applyHookesLawOnSingleSpring(Spring& s);
	float getLengthOfSpring(Vec3 d);
	void performDemo2();
	void printTimeStep(float timeStep, int m1, int m2);
	void drawSprings();
	void performDemo3();
	void performDemo4();
	void clearForces();
	void applyToClickedOnObjects(Vec3 camPos, Vec3 ray, Vec3 inputWorld);
	void checkForWalls();
	void drawOuterBox();
	Vec3 calcReflectionVector(Vec3 d, Vec3 n);


	
};
#endif