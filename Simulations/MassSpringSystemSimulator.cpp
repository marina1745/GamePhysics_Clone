#include "MassSpringSystemSimulator.h"

using namespace std;
MassSpringSystemSimulator::MassSpringSystemSimulator() 
{
	springs.reserve(100);
	masspoints.reserve(100);
	
	m_iTestCase = 0;
	m_externalForce.reserve(27);
	m_newPos.reserve(12);
	m_fDamping = 0;
	m_fMass = 10;
	m_fStiffness = 40;
	m_iIntegrator = EULER;
	m_gravity = (0, -10, 0);
	
}

// UI Functions
const char* MassSpringSystemSimulator::getTestCasesStr() {
	return "Demo 1, Demo 2, Demo 3, Demo 4";
};

void MassSpringSystemSimulator::initUI(DrawingUtilitiesClass* DUC) {
	this->DUC = DUC;
	switch (m_iTestCase)
	{
	case 0:
		break;
	case 1: 
	case 2:{
		TwRemoveVar(DUC->g_pTweakBar, "Timestep");
		*m_timeStep = 0.0005f;
		TwAddVarRW(DUC->g_pTweakBar, "Timestep", TW_TYPE_FLOAT, m_timeStep, "step=0.0001 min=0.0001");
		break;
	}
	case 3: 
	{
		TwRemoveVar(DUC->g_pTweakBar, "Timestep");
		*m_timeStep = 0.0005f;
		TwAddVarRW(DUC->g_pTweakBar, "Timestep", TW_TYPE_FLOAT, m_timeStep, "step=0.0001 min=0.0001");
		TwAddVarRW(DUC->g_pTweakBar, "Use gravity", TW_TYPE_BOOLCPP, &m_useGravity, "");
		TwType TW_TYPE_SIM = TwDefineEnumFromString("Integrator", "Euler, Midpoint");
		m_currentIntegrator_Dem4 = 0;
		TwAddVarRW(DUC->g_pTweakBar, "Integrator", TW_TYPE_SIM, &m_currentIntegrator_Dem4, "");
		TwAddVarRW(DUC->g_pTweakBar, "Mass", TW_TYPE_FLOAT, &m_fMass, "step=1 min=1");
		TwAddVarRW(DUC->g_pTweakBar, "Stiffness", TW_TYPE_FLOAT, &m_fStiffness, "step=1 min=1");
		TwAddVarRW(DUC->g_pTweakBar, "Affect all points on clicking", TW_TYPE_BOOLCPP, &m_affectAllPoints, "");
		TwAddVarRW(DUC->g_pTweakBar, "Surround With Walls", TW_TYPE_BOOLCPP, &m_surroundWithWalls, "");
		break;
	}
	default:break;
	}
};


void MassSpringSystemSimulator::reset() {
	m_mouse.x = m_mouse.y = 0;
	m_trackmouse.x = m_trackmouse.y = 0;
	m_oldtrackmouse.x = m_oldtrackmouse.y = 0;
	
};

void MassSpringSystemSimulator::drawFrame(ID3D11DeviceContext* pd3dImmediateContext) {
	
	switch (m_iTestCase)
	{
	case 0: break;
	case 1:
	case 2:   drawSprings(); break;
	case 3: drawSprings(); drawOuterBox(); break;
	default: break;
	}
	
};
void MassSpringSystemSimulator::drawOuterBox()
{
	if (m_iTestCase == 3 && m_surroundWithWalls)
	{
		Mat4 world = DUC->g_camera.GetWorldMatrix();
		DUC->setUpLighting(Vec3(), 0.4 * Vec3(1, 1, 1), 100, 0.6 * Vec3(1, 1, 1));

		//left
		Mat4 scale, trans;
		scale.initScaling(0.005f, 1, 1);
		trans.initTranslation(-0.5f, 0, 0);
		DUC->drawRigidBody(scale * trans * world);

		//right
		trans.initTranslation(0.5f, 0, 0);
		DUC->drawRigidBody(scale * trans * world);

		//top
		scale.initScaling(1, 0.005f, 1);
		trans.initTranslation(0,0.5f, 0);
		DUC->drawRigidBody(scale * trans * world);

		//bottom
		trans.initTranslation(0, -0.5f, 0);
		DUC->drawRigidBody(scale * trans * world);

		//back
		scale.initScaling(1, 1, 0.005f);
		trans.initTranslation(0, 0,0.5f);
		DUC->drawRigidBody(scale * trans * world);

	}
	

}
void MassSpringSystemSimulator::drawSprings() {
	std::mt19937 eng;
	std::uniform_real_distribution<float> randCol(0.0f, 1.0f);
	
	Vec3 col1 = Vec3(randCol(eng), randCol(eng), randCol(eng));
	for (int i = 0; i < springs.size(); i++)
	{
		DUC->setUpLighting(Vec3(), 0.4 * Vec3(1, 1, 1), 100, 0.6 * col1);
		DUC->drawSphere(masspoints[springs[i].m1].position, Vec3(m_Spheresize,m_Spheresize,m_Spheresize));
		DUC->drawSphere(masspoints[springs[i].m2].position, Vec3(m_Spheresize, m_Spheresize, m_Spheresize));
		DUC->beginLine();
		Vec3 col2= Vec3(randCol(eng), randCol(eng), randCol(eng));
		DUC->drawLine(masspoints[springs[i].m1].position, col2, masspoints[springs[i].m2].position, col2);
		DUC->endLine();
	
	}
	
	
}

void MassSpringSystemSimulator::performDemo1()
{
	
	
	cout << "Euler" << endl;
	setIntegrator(EULER);
	initDemo1To3();
	int m1 = springs[0].m1;
	int m2 = springs[0].m2;
	printTimeStep(0.1f, m1, m2);
	

	cout << "Midpoint" << endl;
	setIntegrator(MIDPOINT);
	initDemo1To3();
	m1 = springs[0].m1;
	m2 = springs[0].m2;
	printTimeStep(0.1f, m1, m2);
	
	
}
void MassSpringSystemSimulator::printTimeStep(float timeStep, int m1, int m2) {
	cout << "Before Timestep" << endl;
	cout << "m1: pos: " << getPositionOfMassPoint(m1) << ", vel: " << getVelocityOfMassPoint(m1) << endl;
	cout << "m2: pos: " << getPositionOfMassPoint(m2) << ", vel: " << getVelocityOfMassPoint(m2) << endl;
	
	simulateTimestep(timeStep);
	cout << "After Timestep" << endl;
	cout << "m1: pos: " << getPositionOfMassPoint(m1) << ", vel: " << getVelocityOfMassPoint(m1) << endl;
	cout << "m2: pos: " << getPositionOfMassPoint(m2) << ", vel: " << getVelocityOfMassPoint(m2) << endl;
}
void MassSpringSystemSimulator::performDemo2()
{
	initDemo1To3();
	setIntegrator(EULER);
}
void MassSpringSystemSimulator::performDemo3()
{
	initDemo1To3();
	
	setIntegrator(MIDPOINT);
}
void MassSpringSystemSimulator::initDemo1To3()
{
	m_gravity = Vec3(0, -10, 0);
	setMass(10);
	setDampingFactor(0);
	setStiffness(40);
	
	springs.clear();
	masspoints.clear();
	int m1 = addMassPoint(Vec3(0, 0, 0), Vec3(-1, 0, 0), false);
	int m2 = addMassPoint(Vec3(0, 2, 0), Vec3(1, 0, 0), false);
	addSpring(m1, m2, 1);
}
void MassSpringSystemSimulator::notifyCaseChanged(int testCase) {
	m_iTestCase = testCase;
	Mat4 m_worldMat = XMMatrixIdentity();
	switch (m_iTestCase)
	{
	case 0:
		cout << "Demo 1\n";
		
		
		performDemo1();
		break;
	case 1:
		cout << "Demo 2\n";
		
		performDemo2();
		break;
	case 2:
		cout << "Demo 3\n";
		

		performDemo3();
		break;
	case 3:
		cout << "Demo 4\n";
		performDemo4();
		break;
	default:
		cout << "Invalid Demo selected...\n";
		break;
	}

};
void MassSpringSystemSimulator::performDemo4()
{
	setMass(10);
	setDampingFactor(0);
	setStiffness(40);
	setIntegrator(EULER);
	
	m_gravity = Vec3(0, -10, 0);

	springs.clear();
	masspoints.clear();
	m_springInitialLength = 0.3f;
	for (float x = -m_springInitialLength; x <= m_springInitialLength; x+=m_springInitialLength)
	{
		for (float y = -m_springInitialLength; y <= m_springInitialLength; y += m_springInitialLength)
		{
			for (float z = -m_springInitialLength; z <= m_springInitialLength; z += m_springInitialLength)
			{
				addMassPoint(Vec3(x, y, z), Vec3(0, 0, 0), false);
				for (int i = 0; i < masspoints.size() - 1; i++)
				{
					if(getLengthOfSpring(masspoints[i].position-Vec3(x,y,z))==m_springInitialLength)
						addSpring(i, masspoints.size()-1,m_springInitialLength);

						
				}
				
			}
		}
	}
	
}

void MassSpringSystemSimulator::externalForcesCalculations(float timeElapsed) {
	m_worldMat = DUC->g_camera.GetWorldMatrix();
	if (m_iTestCase == 3)
	{
		if (m_useGravity)
		{
			m_externalForce = vector<Vec3>(27, m_gravity);
			
		}
		else{
			m_externalForce = vector<Vec3>(27, Vec3(0,0,0));
		}
		Point2D mouseDiff;
		mouseDiff.x = m_trackmouse.x - m_oldtrackmouse.x;
		mouseDiff.y = m_trackmouse.y - m_oldtrackmouse.y;
		
		
		if (mouseDiff.x != 0 || mouseDiff.y != 0)
		{
			Mat4 worldView = Mat4(DUC->g_camera.GetWorldMatrix() * DUC->g_camera.GetViewMatrix());
			
			Mat4 worldViewInv = worldView.inverse();
			Vec3 inputView = Vec3((float)mouseDiff.x, (float)-mouseDiff.y, 0);
			Vec3 inputWorld = worldViewInv.transformVectorNormal(inputView);
			
			
			XMVECTOR v = DUC->g_camera.GetEyePt();
			XMFLOAT4 v2F;    //the float where we copy the v2 vector members
			XMStoreFloat4(&v2F, v);   //the function used to copy

			// find a proper scale!
			float inputScale = 0.0018f*(-v2F.z+1);
			inputWorld = inputWorld * inputScale;
			if (m_affectAllPoints)
				for (Masspoint& m : masspoints)
					m.position += inputWorld;
			else {
				//cout << "x " << m_trackmouse.x << ", y " << m_trackmouse.y << endl;
				Mat4 projInv = Mat4(
					Mat4(1,0,0,0,0,1,0,0,0,0,1,2,0,0,0,1)*
					DUC->g_camera.GetProjMatrix()).inverse();
				int height = DXUTGetWindowHeight();
				int width = DXUTGetWindowWidth();
				//cout << "input " << Vec3((float)m_trackmouse.x, (float)m_trackmouse.y, 0);
				float h = -(((float)m_trackmouse.y) / height * 2 - 1);
				float w = (((float)m_trackmouse.x )/ width * 2 - 1);
				//cout << "h " << h << " w " << w <<endl;
				//cout << "pos " << masspoints[0].position << endl;
				//cout << projInv * Vec3(w, h, -1)<<endl;
				
				Vec3 ray = projInv * Vec3(w, h, -1);
			
				//cout << "ray after proj" << endl;
				//cout << ray << endl;
				//ray = Vec3(ray.x, ray.y, 0);
				//cout << " ray with view" << Mat4(DUC->g_camera.GetViewMatrix()) * ray << endl;
				Vec3 cam = Vec3(v2F.x, v2F.y, v2F.z);
				Vec3 camInv = Mat4(DUC->g_camera.GetViewMatrix()).inverse()* cam;
				//cout << " coord cam" << v2F.x << " " << v2F.y << " " << v2F.z << endl;
				//cout << "cam inv" << Mat4(DUC->g_camera.GetViewMatrix()).inverse() * cam << endl;
				//cout << " ray after invert" << Mat4(DUC->g_camera.GetViewMatrix()).inverse() * ray<<endl;
				ray = Vec3(ray.x, ray.y, camInv.z + 1) - Vec3(0, 0, camInv.z);
				//cout << "--------------------------------------" << endl;
				
				//cout << "new final ray " << ray << endl;
				Vec3 point = Vec3(0, 0, camInv.z) + ray;
				//cout << "point " << Mat4(DUC->g_camera.GetViewMatrix()).inverse()*point << endl;
				//cout << " coord cam" << v2F.x << " " << v2F.y << " " << v2F.z << endl;
				//cout << "ray " << ray << "\n\n\n"<<endl;
				//cout << "point ray" << point - cam << endl;
				applyToClickedOnObjects(Vec3(0,0,v2F.z),ray, inputWorld);
				//cout << "view matrix" << Mat4(DUC->g_camera.GetViewMatrix()) << endl;
				//cout << "world matrix" << Mat4(DUC->g_camera.GetWorldMatrix()) << endl;
			}
			
		}
		
		m_oldtrackmouse.x = m_trackmouse.x;
		m_oldtrackmouse.y = m_trackmouse.y;

		
	}

	
};

void MassSpringSystemSimulator::applyToClickedOnObjects(Vec3 camPos, Vec3 ray,Vec3 inputWorld )
{
	Mat4 view = Mat4(DUC->g_camera.GetViewMatrix());
	Vec3 trans, shear, rot, scale;
	view.decompose(trans, scale, rot, shear);
	Mat4 matrRot, matrShear, matrScale, matrTrans;
	matrRot.initRotationXYZ(rot.x, rot.y, rot.z);
	matrTrans.initTranslation(0, 0, trans.z - 2);

	for (Masspoint& m : masspoints)
	{
		Vec3 pos = Mat4(DUC->g_camera.GetWorldMatrix()).inverse() * m.position;
		
		//cout << " view" << endl;
		//cout << view << endl;
		//cout << " special view" << endl;
		
		//cout << "trans " << trans << endl;
		//cout << "shear " << shear << endl;
		//cout << "rot " << rot << endl;
		//cout << "scale " << scale << endl;
		//cout <<view <<endl;
		
		//cout << "ray " << ray << endl;
		//cout << "pos before " << m.position << endl;
		pos =matrRot* pos;
		//cout << "pos " << pos << endl;
		
		
	
		//check if clicked on
		Vec3 oc = camPos - pos;
		//cout << "oc " << oc << endl;
		float a = dot(ray, ray);
		float b = 2.0 * dot(oc, ray);
		float c = dot(oc, oc) - (m_Spheresize+0.01f) * (m_Spheresize+0.01f);
		float disc = b * b - 4 * a * c;
		if (disc >= 0)
			m.position += inputWorld;
		

	}
}

void MassSpringSystemSimulator::simulateTimestep(float timeStep) {
	if (m_iTestCase == 3)
	{
		if (m_currentIntegrator_Dem4 == 0)
			setIntegrator(EULER);
		else
			setIntegrator(MIDPOINT);
	}
	switch (m_iIntegrator) {
	case EULER: doEulerStep(timeStep);
		break;
	case MIDPOINT: doMidpointStep(timeStep);
	default:
		break;
	}

	
	checkForWalls();
	clearForces();

}
void MassSpringSystemSimulator::checkForWalls()
{
	if (m_surroundWithWalls && m_iTestCase==3)
	{
		bool reachedGround = false;
		for (int i = 0; i < masspoints.size(); i++)
		{ 
			Masspoint& m = masspoints[i];
			//bottom
			if (m.position.y < -m_wallDistanceFromZero + 0.05f)
			{
				m.position = Vec3(m.position.x, m.position.y + 0.05f, m.position.z);
				m.velocity = calcReflectionVector(m.velocity, Vec3(0,1,0));
				m.velocity.y *= 0.8f;
				reachedGround = true;
			}

			//top
			if (m.position.y > m_wallDistanceFromZero -0.05f)
			{
				m.position = Vec3(m.position.x, m.position.y - 0.05f, m.position.z);
				m.velocity = calcReflectionVector(m.velocity, Vec3(0, -1, 0));
				m.velocity.y *= 0.8f;
			}
			//left
			if (m.position.x < -m_wallDistanceFromZero + 0.05f)
			{
				m.position = Vec3(m.position.x+0.05f, m.position.y, m.position.z);
				m.velocity = calcReflectionVector(m.velocity, Vec3(1,0, 0));
				m.velocity.x *= 0.8f;
			}

			//right
			if (m.position.x > m_wallDistanceFromZero - 0.05f)
			{
				m.position = Vec3(m.position.x - 0.05f, m.position.y, m.position.z);
				m.velocity = calcReflectionVector(m.velocity, Vec3(-1, 0, 0));
				m.velocity.x *= 0.8f;
			}

			//back
			
			if (m.position.z < -m_wallDistanceFromZero + 0.05f)
			{
				m.position = Vec3(m.position.x , m.position.y, m.position.z+0.05f);
				m.velocity = calcReflectionVector(m.velocity, Vec3(0,0,1));
				m.velocity.z *= 0.8f;
			}

			//front
			if (m.position.z > m_wallDistanceFromZero - 0.05f)
			{
				m.position = Vec3(m.position.x, m.position.y, m.position.z - 0.05f);
				m.velocity = calcReflectionVector(m.velocity, Vec3(0, 0, -1));
				m.velocity.z *= 0.8f;
			}

		}
		if (reachedGround && m_gravity.y > 0)
			m_gravity.y -= 0.5f;
	}
	

}
Vec3 MassSpringSystemSimulator::calcReflectionVector(Vec3 d, Vec3 n)
{
	return d - 2 * (dot(d, n) * n);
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
		masspoints[s.m1].accelaration = masspoints[s.m1].forces / m_fMass+m_externalForce[s.m1];
		masspoints[s.m2].accelaration = masspoints[s.m2].forces / m_fMass+m_externalForce[s.m2];

		masspoints[s.m1].position += masspoints[s.m1].velocity * 0.5f * timeStep;
		masspoints[s.m2].position += masspoints[s.m2].velocity * 0.5f * timeStep;

		midpointVel1 = masspoints[s.m1].velocity+masspoints[s.m1].accelaration * 0.5f * timeStep;
		midpointVel2 = masspoints[s.m2].velocity + masspoints[s.m2].accelaration * 0.5f * timeStep;

		clearForces();
		applyHookesLawOnSingleSpring(s);
		masspoints[s.m1].accelaration = masspoints[s.m1].forces / m_fMass+m_externalForce[s.m1];
		masspoints[s.m2].accelaration = masspoints[s.m2].forces / m_fMass+m_externalForce[s.m2];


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
		m_newPos.push_back (m.position +timeStep * m.velocity);
	}
	applyHookesLaw();
	for (int i =0; i< masspoints.size();i++)
	{
		Masspoint &m = masspoints[i];
		m.accelaration = m.forces / m_fMass+m_externalForce[i];
		m.velocity = m.velocity + timeStep * m.accelaration;
		m.position = m_newPos[i];
	}
	m_newPos.clear();
	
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
	masspoints[s.m1].forces += -m_fStiffness * (length - s.initialLength) * direction;
	masspoints[s.m2].forces += m_fStiffness * (length - s.initialLength) * direction;
}
float MassSpringSystemSimulator::getLengthOfSpring(Vec3 d)
{
	
	return sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
}

void MassSpringSystemSimulator::onClick(int x, int y)
{
	m_trackmouse.x = x;
	m_trackmouse.y = y;
}

void MassSpringSystemSimulator::onMouse(int x, int y)
{
	m_oldtrackmouse.x = x;
	m_oldtrackmouse.y = y;
	m_trackmouse.x = x;
	m_trackmouse.y = y;
}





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
	Masspoint m = { position,Velocity,isFixed };
	masspoints.push_back(m);
	m_externalForce.push_back(Vec3(0, 0, 0));
	return masspoints.size() - 1;
};

void MassSpringSystemSimulator::addSpring(int masspoint1, int masspoint2, float initialLength) {
	Spring s = { masspoint1,masspoint2,initialLength,m_fDamping };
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

void MassSpringSystemSimulator::setTimeStep(float * timeStep)
{
	m_timeStep = timeStep;
}

void MassSpringSystemSimulator::applyExternalForce(Vec3 force)
{
	m_externalForce.clear();
	for (Masspoint& m : masspoints)
		m_externalForce.push_back(force);
}
