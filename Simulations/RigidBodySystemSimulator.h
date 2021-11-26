#ifndef RIGIDBODYSYSTEMSIMULATOR_h
#define RIGIDBODYSYSTEMSIMULATOR_h
#include "Simulator.h"
//add your header for your rigid body system, for e.g.,
//#include "rigidBodySystem.h" 

#define TESTCASEUSEDTORUNTEST 2

using namespace std;


struct RigidBody {
	Vec3 center = Vec3(0, 0, 0);
	Vec3 size = Vec3(0, 0, 0);
	int mass = 1;
	Quat currentOrientation = Quat(0);
	Vec3 linVel = Vec3(0, 0, 0), angVel = Vec3(0, 0, 0);
	Vec3 torque = Vec3(0, 0, 0);
	Mat4 inertia;
	Vec3 currentForce = Vec3(0, 0, 0);
	Vec3 angularMomentum = Vec3(0, 0, 0);
};

class RigidBodySystemSimulator:public Simulator{


public:



	// Construtors
	RigidBodySystemSimulator();

	
	
	// Functions
	const char * getTestCasesStr();
	void initUI(DrawingUtilitiesClass * DUC);
	void reset();
	void drawFrame(ID3D11DeviceContext* pd3dImmediateContext);
	void notifyCaseChanged(int testCase);
	void externalForcesCalculations(float timeElapsed);
	void simulateTimestep(float timeStep);
	void onClick(int x, int y);
	void onMouse(int x, int y);

	// ExtraFunctions
	int getNumberOfRigidBodies();
	Vec3 getPositionOfRigidBody(int i);
	Vec3 getLinearVelocityOfRigidBody(int i);
	Vec3 getAngularVelocityOfRigidBody(int i);
	void applyForceOnBody(int i, Vec3 loc, Vec3 force);
	void addRigidBody(Vec3 position, Vec3 size, int mass);
	void setOrientationOf(int i,Quat orientation);
	void setVelocityOf(int i, Vec3 velocity);


	int m_iTestCase = 0;
private:

	//my own stuff
	void clear();
	void performDemo1();
	void performDemo2();
	std::vector<RigidBody> boxes;

	void calcInertia(RigidBody& rb);

	float m_timeFactor;


	// Attributes
	// add your RigidBodySystem data members, for e.g.,
	// RigidBodySystem * m_pRigidBodySystem; 
	Vec3 m_externalForce;
	
	// UI Attributes
	Point2D m_mouse;
	Point2D m_trackmouse;
	Point2D m_oldtrackmouse;
	
};


#endif