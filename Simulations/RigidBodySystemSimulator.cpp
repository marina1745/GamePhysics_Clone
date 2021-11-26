#include "RigidBodySystemSimulator.h"

RigidBodySystemSimulator::RigidBodySystemSimulator() {
	m_iTestCase = 0;
	m_timeFactor = 1;
	reset();

}

// Functions
const char* RigidBodySystemSimulator::getTestCasesStr()
{
	return "Demo 1,Demo 2,Demo 3,Demo 4";
}
void RigidBodySystemSimulator::initUI(DrawingUtilitiesClass* DUC) {
	this->DUC = DUC;
	switch (m_iTestCase)
	{
	case 1:
		TwAddVarRW(DUC->g_pTweakBar, "Time / Spinning Factor", TW_TYPE_FLOAT, &m_timeFactor, "min=0.5 step=0.1");
		break;
	case 2:
		TwAddVarRW(DUC->g_pTweakBar, "Time / Spinning Factor", TW_TYPE_FLOAT, &m_timeFactor, "min=0.5 step=0.1");
		TwAddVarRW(DUC->g_pTweakBar, "Collision Cofficient", TW_TYPE_FLOAT, &m_c, "min=0 max=1 step=0.1");
	case 3:
		TwAddVarRW(DUC->g_pTweakBar, "Time / Spinning Factor", TW_TYPE_FLOAT, &m_timeFactor, "min=0.5 step=0.1");
		TwAddVarRW(DUC->g_pTweakBar, "Collision Cofficient", TW_TYPE_FLOAT, &m_c, "min=0 max=1 step=0.1");
		TwAddVarRW(DUC->g_pTweakBar, "Currently Selected Box", TW_TYPE_INT32, &m_currentlySelected, "min=0 max=3 step=1");
	default:
		break;
	}
	
}
void RigidBodySystemSimulator::reset() {
	m_mouse.x = m_mouse.y = 0;
	m_trackmouse.x = m_trackmouse.y = 0;
	m_oldtrackmouse.x = m_oldtrackmouse.y = 0;
	
	clear();

}
void RigidBodySystemSimulator::drawFrame(ID3D11DeviceContext* pd3dImmediateContext) {
	switch (m_iTestCase)
	{
	case 1:
	case 2:
	case 3: {
		
		Mat4 scale, rotation, translation;
		Vec3 col2 = Vec3(0.3f, 0.8f, 0.6f);
		Vec3 col3 = Vec3(0.9f, 0.3f, 0.3f);
		Vec3 col1 = Vec3(1, 1, 1);
		DUC->setUpLighting(Vec3(0, 0, 0), 0.4 * Vec3(1, 1, 1), 2000.0, col1);
;		for (int i =0; i< boxes.size();i++)
		{
			RigidBody& rb = boxes[i];
			if (rb.isVisible)
			{
				if(rb.isFixed)
					DUC->setUpLighting(Vec3(0, 0, 0), 0.4 * Vec3(1, 1, 1), 2000.0, col1);
				else if(m_iTestCase==3 &&i == m_currentlySelected)
					DUC->setUpLighting(Vec3(0, 0, 0), 0.4 * Vec3(1, 1, 1), 2000.0, col3);
				else
					DUC->setUpLighting(Vec3(0, 0, 0), 0.4 * Vec3(1, 1, 1), 2000.0, col2);
				scale.initScaling(rb.size.x, rb.size.y, rb.size.z);
				rotation = rb.currentOrientation.getRotMat();
				translation.initTranslation(rb.center.x, rb.center.y, rb.center.z);
				Mat4 objWorld = scale * rotation * translation * DUC->g_camera.GetWorldMatrix();
				DUC->drawRigidBody(objWorld);
			}
		}
		break;
	}
	default:
		break;
	}
}

void RigidBodySystemSimulator::calcInertia(RigidBody& rb)
{
	Mat4 result(0);
	/*
	* 
	* https://en.wikipedia.org/wiki/List_of_moments_of_inertia
	* I_h= 1/12 * m * (w^2 + d^2)
	* I_w= 1/12 * m * (h^2 + d^2)
	* I_d= 1/12 * m * (w^2 + h^2)
	*/
	
	result.value[0][0] = 1.0f / 12.0f * rb.mass * (rb.size.y*rb.size.y+rb.size.z*rb.size.z);
	result.value[1][1] = 1.0f / 12.0f * rb.mass * (rb.size.x * rb.size.x + rb.size.z * rb.size.z);
	result.value[2][2] = 1.0f / 12.0f * rb.mass * (rb.size.y * rb.size.y + rb.size.x * rb.size.x);
	result.value[3][3] = 1.0f;
	rb.inertia = result;
}
void RigidBodySystemSimulator::notifyCaseChanged(int testCase) {
	clear();
	m_iTestCase = testCase;
	switch (testCase)
	{
	case 0: 
		cout << "Demo 1 " << endl;
		performDemo1();
		break;
	case 1:
		cout << "Demo 2" << endl;

		performDemo2();
		break;
	case 2:
		cout << "Demo 3" << endl;
		performDemo3();
		break;
	case 3:
		cout << "Demo 4" << endl;
		performDemo4();
		break;
	default: cout << "Error: Invalid Test Case" << endl;
		break;
	}


	
}

void RigidBodySystemSimulator::performDemo4()
{

	addRigidBody(Vec3(-0.5, 0.5, 0), Vec3(0.5, 0.5, 0.5), 1);
	addRigidBody(Vec3(0.5, 0.5, 0), Vec3(0.5, 0.5, 0.5), 1);
	addRigidBody(Vec3(0.5, -0.5, 0), Vec3(0.5, 0.5, 0.5), 1);
	addRigidBody(Vec3(-0.5, -0.5, 0), Vec3(0.5, 0.5, 0.5), 1);

	//walls
	//behind
	addRigidBody(Vec3(0, 0, -1), Vec3( 2, 0.001f, 2), 1);
	boxes[boxes.size() - 1].isFixed = true;
	boxes[boxes.size() - 1].isVisible = false;
	//front
	addRigidBody(Vec3(0, 0,1), Vec3(2, 0.001f, 2), 1);
	boxes[boxes.size() - 1].isFixed = true;
	
	//bottom
	addRigidBody(Vec3(0, -1, 0), Vec3(0.001f, 2, 2), 1);
	boxes[boxes.size() - 1].isFixed = true;
	//top
	addRigidBody(Vec3(0, 1,0), Vec3(0.001f, 2, 2), 1);
	boxes[boxes.size() - 1].isFixed = true;

	//left
	addRigidBody(Vec3(-1,0 , 0), Vec3( 2, 2, 0.001f), 1);
	boxes[boxes.size() - 1].isFixed = true;
	//right
	addRigidBody(Vec3(1,0, 0), Vec3( 2, 2, 0.001f), 1);
	boxes[boxes.size() - 1].isFixed = true;


	
	


}
void RigidBodySystemSimulator::performDemo3()
{


	addRigidBody(Vec3(-0.1f, -0.2f, 0.1f), Vec3(0.4f, 0.2f, 0.2f), 100.0f);
	addRigidBody(Vec3(0.0f, 0.8f, 0.0f), Vec3(0.4f, 0.2f, 0.2f), 100.0);
	setOrientationOf(1, Quat(Vec3(0.0f, 0.0f, 1.0f), (float)(M_PI) * 0.25f));
	setVelocityOf(1, Vec3(0.0f, -0.1f, 0.05f));
	m_checkForCollisions = true;

}
void RigidBodySystemSimulator::performDemo2() {
	addRigidBody(Vec3(0, 0, 0), Vec3(1, 0.6f, 0.5f), 2);
	setOrientationOf(0, Quat(Vec3(0.0f, 0.0f, 1.0f), (float)(M_PI) * 0.5f));
	applyForceOnBody(0, Vec3(0.3f, 0.5f, 0.25f), Vec3(1.0f, 1.0f, 0.0f));
	
	m_checkForCollisions = false;
}
void RigidBodySystemSimulator :: performDemo1() {
	m_checkForCollisions = false;
	addRigidBody( Vec3(0,0,0),Vec3(1, 0.6f, 0.5f),2 );
	setOrientationOf(0, Quat(Vec3(0.0f, 0.0f, 1.0f), (float)(M_PI) * 0.5f));
	applyForceOnBody(0, Vec3(0.3f, 0.5f, 0.25f), Vec3(1.0f, 1.0f, 0.0f));
	m_timeFactor = 1;
	
	simulateTimestep(2.0f);
	
	cout << "-----------------Results after performing Demo 1:--------------------- " << endl;
	cout << "Linear Velocity: " << boxes[0].linVel << endl;
	cout << "Angular Velocity: " << boxes[0].angVel << endl;
	cout << "Position of Point (-0.3,-0.5,-0.25): " << boxes[0].linVel + cross(boxes[0].angVel, boxes[0].center+Vec3(-0.3, -0.5, -0.25)) << endl;



	

}

void RigidBodySystemSimulator::clear() {
	boxes.clear();
}
void RigidBodySystemSimulator::externalForcesCalculations(float timeElapsed) {
	//external Forces == Interaction stuff

	if (m_iTestCase != 0)
	{
		Point2D mouseDiff;
		mouseDiff.x = m_trackmouse.x - m_oldtrackmouse.x;
		mouseDiff.y = m_trackmouse.y - m_oldtrackmouse.y;
		if (mouseDiff.x != 0 || mouseDiff.y != 0)
		{

			Mat4 worldViewInv = Mat4(DUC->g_camera.GetWorldMatrix() * DUC->g_camera.GetViewMatrix());
			worldViewInv = worldViewInv.inverse();
			Vec3 inputView = Vec3((float)mouseDiff.x, (float)-mouseDiff.y, 0);
			Vec3 inputWorld = worldViewInv.transformVectorNormal(inputView);
			// find a proper scale!
			float inputScale = 0.015f;
			inputWorld = inputWorld * inputScale;

			for (int i =0; i< boxes.size(); i++)
			{
				if (m_iTestCase != 3|| i == m_currentlySelected)
				{
					RigidBody& rb = boxes[i];
					float x = rand() % 2 > 0 ? rb.size.x : -rb.size.x;
					float y = rand() % 2 > 0 ? rb.size.y : -rb.size.y;
					float z = rand() % 2 > 0 ? rb.size.z : -rb.size.z;

					Vec3 chosenPoint = Vec3(x, y, z);
					
					applyForceOnBody(i, rb.center + chosenPoint, inputWorld / (1.0f * rb.mass));
				}
				
			}
		}
		
	}

}
void RigidBodySystemSimulator::simulateTimestep(float timeStep) {
	
	for (int i =0; i< boxes.size();i++)

	{
		RigidBody& rb = boxes[i];
		
			//Collisions
			for (int j =0; j < boxes.size(); j++)
			{

				if (i == j)
					continue;
				RigidBody& other = boxes[j];
				// Erstelle Matrizen
				Mat4 sizeA, transA;
				sizeA.initScaling(rb.size.x, rb.size.y, rb.size.z);
				transA.initTranslation(rb.center.x, rb.center.y, rb.center.z);

				Mat4 sizeB, transB;
				sizeB.initScaling(other.size.x, other.size.y, other.size.z);
				transB.initTranslation(other.center.x, other.center.y, other.center.z);


				Mat4 o2W_A = sizeA * rb.currentOrientation.getRotMat() * transA;
				Mat4 o2W_B = sizeB * other.currentOrientation.getRotMat() * transB;

				CollisionInfo info = checkCollisionSAT(o2W_A, o2W_B);

				if (info.isValid)
				{
					calculateImpulse(rb, other, info.normalWorld, info.collisionPointWorld);
				}
			
		}

		rb.center += timeStep * rb.linVel;
		rb.linVel += timeStep * rb.currentForce / rb.mass;
		Quat oldRot = rb.currentOrientation.unit();
		Vec3 angVel = rb.angVel;

		Quat newRot = oldRot +  (Quat(angVel.x, angVel.y, angVel.z, 0.0f) * oldRot)*(timeStep / 2.0f);

		Mat4 newRotMat = newRot.unit().getRotMat();
		newRotMat.transpose();
		rb.currentOrientation= Quat(newRotMat);
		rb.angularMomentum += timeStep * rb.torque*m_timeFactor;

	
		Mat4 rotT = rb.currentOrientation.getRotMat();
		rotT.transpose();
		Mat4 inert = rotT * rb.inertia.inverse() * rb.currentOrientation.getRotMat();

		rb.angVel = inert * rb.angularMomentum;
		
	}

	for (RigidBody& rb : boxes)
	{
		rb.currentForce = Vec3(0.0f);
		rb.torque = Vec3(0.0f);
	}
}
void RigidBodySystemSimulator::onClick(int x, int y)
{
	m_trackmouse.x = x;
	m_trackmouse.y = y;
}
void RigidBodySystemSimulator::onMouse(int x, int y)
{
	m_oldtrackmouse.x = x;
	m_oldtrackmouse.y = y;
	m_trackmouse.x = x;
	m_trackmouse.y = y;
}

// ExtraFunctions
int RigidBodySystemSimulator::getNumberOfRigidBodies() {
	return boxes.size();
}
Vec3 RigidBodySystemSimulator::getPositionOfRigidBody(int i) {
	return boxes[i].center;
}
Vec3 RigidBodySystemSimulator::getLinearVelocityOfRigidBody(int i) {
	return boxes[i].linVel;
}
Vec3 RigidBodySystemSimulator::getAngularVelocityOfRigidBody(int i) {
	return boxes[i].angVel;
}
void RigidBodySystemSimulator::applyForceOnBody(int i, Vec3 loc, Vec3 force) {
	 RigidBody &rb=boxes[i];	
	
	rb.torque += cross(loc - rb.center, force);
	rb.currentForce+= force;
}
void RigidBodySystemSimulator::addRigidBody(Vec3 position, Vec3 size, int mass) {
	boxes.push_back(RigidBody{ position,size,mass });
	calcInertia(boxes[boxes.size() - 1]);
}
void RigidBodySystemSimulator::setOrientationOf(int i, Quat orientation)
{
	boxes[i].currentOrientation = orientation.unit();
}
// I assume linear velocity???
void RigidBodySystemSimulator::setVelocityOf(int i, Vec3 velocity)
{
	boxes[i].linVel = velocity;
}

void RigidBodySystemSimulator::calculateImpulse(RigidBody& a, RigidBody& b, Vec3 normal, Vec3 collisionPoint)
{
	
	if (a.isFixed && b.isFixed)
		return;
	Vec3 x_a = collisionPoint - a.center;
	Vec3 v_a = a.linVel + cross(a.angVel, x_a);

	
	Vec3 x_b = collisionPoint- b.center;
	Vec3 v_b = b.linVel + cross(b.angVel, x_b);

	Vec3 r_vel = v_a - v_b;

	if (dot(r_vel, normal) <= 0)
	{
		
		Mat4 a_invertInertia, b_invertInertia;
		float massAInv, massBInv;
		if (a.isFixed)
		{
			a_invertInertia = Mat4(0);
			massAInv = 0;
		}
		else {
			a_invertInertia = a.inertia.inverse();
			massAInv = 1.0f / a.mass;
		}
			
		if (b.isFixed) {
			b_invertInertia = Mat4(0);
			massBInv = 0;
		}
			
		else {
			b_invertInertia = b.inertia.inverse();
			massBInv= 1.0f/b.mass;
		}
			
		Mat4 rotA= a.currentOrientation.getRotMat();
		rotA.transpose();
		Mat4 inertiaA = rotA * a_invertInertia * a.currentOrientation.getRotMat();
		
		Mat4 rotB = b.currentOrientation.getRotMat();
		rotB.transpose();
		Mat4 inertiaB = rotB * b_invertInertia* b.currentOrientation.getRotMat();
		
		cout << " inertia A " << inertiaA << endl;
		cout << " inertia B " << inertiaB << endl;
		cout << " x a " << x_a << endl;
		cout << " x b " << x_b << endl;

		Vec3 angA = cross(inertiaA.transformVectorNormal(cross(x_a, normal)), x_a);
		Vec3 angB = cross(inertiaB.transformVectorNormal(cross(x_b, normal)), x_b);

		cout << " angA " << angA<< endl;
		cout << " angB " << angB << endl;
		
		Vec3 numerator = -1.0f*((1.0f + m_c) * r_vel * normal);
		Vec3 denominator = massAInv+ massBInv + ((angA + angB) * normal);
		cout << "num" << numerator << endl;
		cout << "denom " << denominator << endl;
		Vec3 J = numerator / denominator;

		if (!a.isFixed)
		{
			a.linVel += J * normal * massAInv;
			a.angularMomentum += cross(x_a, J * normal);
		}
		if (!b.isFixed)
		{

			b.linVel -= J * normal * massBInv;

			b.angularMomentum -= cross(x_b, J * normal);
		}
		
	}
}