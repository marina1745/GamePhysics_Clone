#include "MassSpringSystemSimulator.h"

using namespace std;
MassSpringSystemSimulator::MassSpringSystemSimulator() 
{
	springs.reserve(100);
	masspoints.reserve(100);
	
	m_iTestCase = 0;
	m_externalForce = Vec3(0, 0, 0);
	m_fDamping = 0;
	m_fMass = 10;
	m_fStiffness = 40;
	m_iIntegrator = EULER;
	
}

// UI Functions
const char* MassSpringSystemSimulator::getTestCasesStr() {
	return "Demo 1, Demo 2, Demo 3, Demo 4";
};

void MassSpringSystemSimulator::initUI(DrawingUtilitiesClass* DUC) {
	this->DUC = DUC;
};

void MassSpringSystemSimulator::reset() {

};

void MassSpringSystemSimulator::drawFrame(ID3D11DeviceContext* pd3dImmediateContext) {

};

void MassSpringSystemSimulator::performDemo1()
{
	int m1 = addMassPoint(Vec3(0, 0, 0), Vec3(-1, 0, 0), false);
	int m2 = addMassPoint(Vec3(0, 2, 0), Vec3(1, 0, 0), false);
	addSpring(m1, m2, 1);
	
	cout << "Euler" << endl;
	cout << "Before Timestep" << endl;
	cout << "m1: pos: " << getPositionOfMassPoint(m1) <<", vel: "<<getVelocityOfMassPoint(m1)<<endl;
	cout << "m2: pos: " << getPositionOfMassPoint(m2) << ", vel: " << getVelocityOfMassPoint(m2) << endl;
	setIntegrator(EULER);
	simulateTimestep(0.1f);
	cout << "After Timestep" << endl;
	cout << "m1: pos: " << getPositionOfMassPoint(m1) << ", vel: " << getVelocityOfMassPoint(m1) << endl;
	cout << "m2: pos: " << getPositionOfMassPoint(m2) << ", vel: " << getVelocityOfMassPoint(m2) << endl;
	
	masspoints[m1].position = Vec3(0, 0, 0);
	masspoints[m1].velocity = Vec3(-1, 0, 0);
	masspoints[m1].accelaration = Vec3(0, 0, 0);
	masspoints[m2].position = Vec3(0, 2, 0);
	masspoints[m2].velocity = Vec3(1, 0, 0);
	masspoints[m2].accelaration = Vec3(0, 0, 0);

	
	cout << "Midpoint" << endl;
	cout << "Before Timestep" << endl;
	cout << "m1: pos: " << getPositionOfMassPoint(m1) << ", vel: " << getVelocityOfMassPoint(m1) << endl;
	cout << "m2: pos: " << getPositionOfMassPoint(m2) << ", vel: " << getVelocityOfMassPoint(m2) << endl;
	setIntegrator(MIDPOINT);
	simulateTimestep(0.1f);
	cout << "After Timestep" << endl;
	cout << "m1: pos: " << getPositionOfMassPoint(m1) << ", vel: " << getVelocityOfMassPoint(m1) << endl;
	cout << "m2: pos: " << getPositionOfMassPoint(m2) << ", vel: " << getVelocityOfMassPoint(m2) << endl;
	
}

void MassSpringSystemSimulator::notifyCaseChanged(int testCase) {
	m_iTestCase = testCase;
	switch (m_iTestCase)
	{
	case 0:
		cout << "Demo 1\n";
		m_iTestCase = 0;
		setMass(10);
		setDampingFactor(0);
		setStiffness(40);
		m_externalForce = Vec3(0, 0, 0);
		springs.clear();
		masspoints.clear();
		
		performDemo1();
		break;
	case 1:
		cout << "Demo 2\n";
		
		break;
	case 2:
		cout << "Demo 3\n";
		break;
	case 3:
		cout << "Demo 4\n";
		break;
	default:
		cout << "Invalid Demo selected...\n";
		break;
	}

};

void MassSpringSystemSimulator::externalForcesCalculations(float timeElapsed) {

};

void MassSpringSystemSimulator::simulateTimestep(float timeStep) {

	switch (m_iIntegrator) {
	case EULER: doEulerStep(timeStep);
		break;
	case MIDPOINT: doMidpointStep(timeStep);
	default:
		break;
	}


	clearForces();

}
void MassSpringSystemSimulator::clearForces()
{
	for (Masspoint& m : masspoints)
		m.forces = Vec3(0, 0, 0);

}
void MassSpringSystemSimulator::doMidpointStep(float timeStep)
{
	Vec3 oldPos1, oldPos2, midpointVel1, midpointVel2;
	for (Spring& s: springs)
	{
		oldPos1 = masspoints[s.m1].position;
		oldPos2 = masspoints[s.m2].position;
		clearForces();
		applyHookesLawOnSingleSpring(s);
		masspoints[s.m1].accelaration = masspoints[s.m1].forces / masspoints[s.m1].mass;
		masspoints[s.m2].accelaration = masspoints[s.m2].forces / masspoints[s.m2].mass;

		masspoints[s.m1].position += masspoints[s.m1].velocity * 0.5f * timeStep;
		masspoints[s.m2].position += masspoints[s.m2].velocity * 0.5f * timeStep;

		midpointVel1 = masspoints[s.m1].velocity+masspoints[s.m1].accelaration * 0.5f * timeStep;
		midpointVel2 = masspoints[s.m2].velocity + masspoints[s.m2].accelaration * 0.5f * timeStep;

		clearForces();
		applyHookesLawOnSingleSpring(s);
		masspoints[s.m1].accelaration = masspoints[s.m1].forces / masspoints[s.m1].mass;
		masspoints[s.m2].accelaration = masspoints[s.m2].forces / masspoints[s.m2].mass;

		masspoints[s.m1].position = oldPos1 + midpointVel1 * timeStep;
		masspoints[s.m2].position = oldPos2 + midpointVel2 * timeStep;

		masspoints[s.m1].velocity += masspoints[s.m1].accelaration * timeStep;
		masspoints[s.m2].velocity += masspoints[s.m2].accelaration * timeStep;
	}
}
void MassSpringSystemSimulator::doEulerStep(float timeStep)
{
	for (Masspoint& m : masspoints)
	{
		m.newPos = m.position +timeStep * m.velocity;
	}
	applyHookesLaw();
	for (Masspoint& m : masspoints)
	{
		m.accelaration = m.forces / m.mass;
		m.velocity = m.velocity + timeStep * m.accelaration;
		m.position = m.newPos;
	}
	
}
void MassSpringSystemSimulator::applyHookesLaw()
{
	for (Spring &s : springs)
	{
		applyHookesLawOnSingleSpring(s);
	}
}
void MassSpringSystemSimulator::applyHookesLawOnSingleSpring(Spring& s)
{
	Vec3 d = masspoints[s.m1].position - masspoints[s.m2].position;
	float length = getLengthOfSpring(d);
	Vec3 direction = d / length;
	masspoints[s.m1].forces += -s.stiffness * (length - s.initialLength) * direction;
	masspoints[s.m2].forces += s.stiffness * (length - s.initialLength) * direction;
}
float MassSpringSystemSimulator::getLengthOfSpring(Vec3 d)
{
	
	return sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
}

void MassSpringSystemSimulator::onClick(int x, int y) {

};

void MassSpringSystemSimulator::onMouse(int x, int y) {

};





// Specific Functions
void MassSpringSystemSimulator::setMass(float mass) {
	m_fMass = mass;
};

void MassSpringSystemSimulator::setStiffness(float stiffness) {
	m_fStiffness = stiffness;
};

void MassSpringSystemSimulator::setDampingFactor(float damping) {
	m_fDamping = damping;
};

int MassSpringSystemSimulator::addMassPoint(Vec3 position, Vec3 Velocity, bool isFixed) {
	Masspoint m = { m_fMass,position,Velocity,isFixed };
	masspoints.push_back(m);
	return masspoints.size() - 1;
};

void MassSpringSystemSimulator::addSpring(int masspoint1, int masspoint2, float initialLength) {
	Spring s = { masspoint1,masspoint2,initialLength,m_fStiffness,m_fDamping };
	springs.push_back(s);
	
};

int MassSpringSystemSimulator::getNumberOfMassPoints() {
	return masspoints.size();
};

int MassSpringSystemSimulator::getNumberOfSprings() {
	return springs.size();
};

Vec3 MassSpringSystemSimulator::getPositionOfMassPoint(int index) {
	return masspoints[index].position;
};

Vec3 MassSpringSystemSimulator::getVelocityOfMassPoint(int index) {
	return masspoints[index].velocity;
};



void MassSpringSystemSimulator::applyExternalForce(Vec3 force) {
	for (Masspoint m : masspoints)
		m.accelaration += force;
};