#include "DiffusionSimulator.h"
#include "pcgsolver.h"
using namespace std;

Grid::Grid(){
	Grid(16, 16);
}
Grid::Grid(int height, int width):temps(height*width,0.0f)
{
	//std::cout << "setting height & width " << height;
	this->height = height;
	//std::cout << "height " << this->height << endl;
	this->width = width;

	//std::cout << "temps size " << temps.size() << endl;
}

bool Grid::isBorderCell(int index)
{
	if (index < width)
		return true;
	if (index >= width * (height - 1))
		return true;
	if (index % width == 0 || index % width == width - 1)
		return true;
	return false;
}

float Grid::getTemperatureAt(int index)
{
	return this->temps[index];
}
void Grid::setTemperatureAt(int index, float value)
{
	this->temps[index] = value;
}
int Grid::getSizeOfGrid()
{
	return temps.size();
}

int Grid::getIndexOf(int x, int y)
{
	return x * this->width + y;
}

int Grid::getWidth()
{
	return this->width;
}

int Grid::getHeight()
{
	return this->height;
}


void Grid::fillWithRandomValues(std::mt19937 eng)
{
	for (int i = 0; i < temps.size(); i++)
	{
		if (!isBorderCell(i))
		{
			
			std::uniform_real_distribution<float> randTemp(-1.0f, 1.0f);
			temps[i] = randTemp(eng);
		}
	}
}


DiffusionSimulator::DiffusionSimulator()
{
	m_iTestCase = 0;
	m_vfMovableObjectPos = Vec3();
	m_vfMovableObjectFinalPos = Vec3();
	m_vfRotate = Vec3();
	m_m = 16;
	m_n = 16;
	m_alpha = 0.9f;
	// to be implemented
}

const char * DiffusionSimulator::getTestCasesStr(){
	return "Explicit_solver, Implicit_solver";
}

void DiffusionSimulator::reset(){
		m_mouse.x = m_mouse.y = 0;
		m_trackmouse.x = m_trackmouse.y = 0;
		m_oldtrackmouse.x = m_oldtrackmouse.y = 0;

}

void DiffusionSimulator::initUI(DrawingUtilitiesClass * DUC)
{
	this->DUC = DUC;
	TwAddVarRW(DUC->g_pTweakBar, "m", TW_TYPE_INT32, &m_m, "min=1");
	TwAddVarRW(DUC->g_pTweakBar, "n", TW_TYPE_INT32, &m_n, "min=1");
	TwAddVarRW(DUC->g_pTweakBar, "alpha", TW_TYPE_FLOAT, &m_alpha, "min=0.1 step=0.1");
	// to be implemented
}

void DiffusionSimulator::notifyCaseChanged(int testCase)
{
	m_iTestCase = testCase;
	m_vfMovableObjectPos = Vec3(0, 0, 0);
	m_vfRotate = Vec3(0, 0, 0);
	
	//
	//to be implemented
	//
	switch (m_iTestCase)
	{
	case 0:
		cout << "Explicit solver!\n";
		performDemo1();
		break;
	case 1:
		cout << "Implicit solver!\n";
		break;
	default:
		cout << "Empty Test!\n";
		break;
	}
}
void DiffusionSimulator::performDemo1()
{
	
	T = new Grid(m_m,m_n);
	initDrawingVariables();
	T->fillWithRandomValues(eng);
}
void DiffusionSimulator::initDrawingVariables()
{
	m_startPosition = Vec3(-((float)T->getWidth()) / 2 * m_drawStepSize, ((float)T->getHeight()) / 2 * m_drawStepSize, 0.0f);

}

Grid* DiffusionSimulator::diffuseTemperatureExplicit(float timeStep) {//add your own parameters
	
	Grid* newT = new Grid(m_m,m_n);
	for (int i = 0; i < T->getHeight(); i++)
	{
		for (int j = 0; j < T->getWidth(); j++) {
			int index = newT->getIndexOf(i, j);

			if (T->isBorderCell(index))
				newT->setTemperatureAt(index, 0.0f);
			else {
				newT->setTemperatureAt(index,  m_alpha * timeStep * (T->getTemperatureAt(T->getIndexOf(i+1,j)) 
					+ T->getTemperatureAt(T->getIndexOf(i-1,j)) + T->getTemperatureAt(T->getIndexOf(i,j+1)) 
					+ T->getTemperatureAt(T->getIndexOf(i,j-1)) - 4 * (T->getTemperatureAt(T->getIndexOf(i, j)))) 
						+ T->getTemperatureAt(T->getIndexOf(i, j)));

			}
		}
		
	}
	delete T;
	return newT;
}

void setupB(std::vector<Real>& b) {//add your own parameters
	// to be implemented
	//set vector B[sizeX*sizeY]
	for (int i = 0; i < 25; i++) {
		b.at(i) = 0;
	}
}

void fillT() {//add your own parameters
	// to be implemented
	//fill T with solved vector x
	//make sure that the temperature in boundary cells stays zero
}

void setupA(SparseMatrix<Real>& A, double factor) {//add your own parameters
	// to be implemented
	//setup Matrix A[sizeX*sizeY*sizeZ, sizeX*sizeY*sizeZ]
	// set with:  A.set_element( index1, index2 , value );
	// if needed, read with: A(index1, index2);
	// avoid zero rows in A -> set the diagonal value for boundary cells to 1.0
	for (int i = 0; i < 25; i++) {
			A.set_element(i, i, 1); // set diagonal
	}
}


void DiffusionSimulator::diffuseTemperatureImplicit() {//add your own parameters
	// solve A T = b
	// to be implemented
	const int N = 25;//N = sizeX*sizeY*sizeZ
	SparseMatrix<Real> *A = new SparseMatrix<Real> (N);
	std::vector<Real> *b = new std::vector<Real>(N);

	setupA(*A, 0.1);
	setupB(*b);

	// perform solve
	Real pcg_target_residual = 1e-05;
	Real pcg_max_iterations = 1000;
	Real ret_pcg_residual = 1e10;
	int  ret_pcg_iterations = -1;

	SparsePCGSolver<Real> solver;
	solver.set_solver_parameters(pcg_target_residual, pcg_max_iterations, 0.97, 0.25);

	std::vector<Real> x(N);
	for (int j = 0; j < N; ++j) { x[j] = 0.; }

	// preconditioners: 0 off, 1 diagonal, 2 incomplete cholesky
	solver.solve(*A, *b, x, ret_pcg_residual, ret_pcg_iterations, 0);
	// x contains the new temperature values
	fillT();//copy x to T
}



void DiffusionSimulator::simulateTimestep(float timeStep)
{
	if (m_n != T->getWidth() || m_m != T->getHeight())
	{
		if (m_iTestCase == 0)
			performDemo1();
	}
	// to be implemented
	// update current setup for each frame
	switch (m_iTestCase)
	{
	case 0:
		T = diffuseTemperatureExplicit(timeStep);
		break;
	case 1:
		diffuseTemperatureImplicit();
		break;
	}
}

void DiffusionSimulator::drawObjects()
{
	Vec3 curPos = m_startPosition;
	
	for (int i = 0; i < T->getSizeOfGrid(); i++)
	{
		Vec3 color;
		if(T->getTemperatureAt(i)<0)
			color = T->getTemperatureAt(i) * Vec3(0,0.995,0.995) + Vec3(0,0.005,0.005);
		else
			color = T->getTemperatureAt(i) * Vec3(0.995, 0.995, 0.995) + Vec3(0.005, 0.005, 0.005);
		DUC->setUpLighting(Vec3(),  Vec3(0.9,0.9,0.9), 20,  color);
		DUC->drawSphere(curPos, Vec3(m_SphereSize, m_SphereSize, m_SphereSize));
		if (i % T->getWidth() == T->getWidth() - 1)
		{
			curPos.x = m_startPosition.x;
			curPos.y -= m_drawStepSize;
		}
		else
			curPos.x += m_drawStepSize;
		
	}
}


void DiffusionSimulator::drawFrame(ID3D11DeviceContext* pd3dImmediateContext)
{
	drawObjects();
}

void DiffusionSimulator::onClick(int x, int y)
{
	m_trackmouse.x = x;
	m_trackmouse.y = y;
}

void DiffusionSimulator::onMouse(int x, int y)
{
	m_oldtrackmouse.x = x;
	m_oldtrackmouse.y = y;
	m_trackmouse.x = x;
	m_trackmouse.y = y;
}
