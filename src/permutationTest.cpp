/*
 * permutationTest.cpp
 *
 *  Created on: Jul 27, 2018
 *      Author: tim
 */

#include <iostream>
#include <Eigen/Core>

//Note that this assumes that the segment moves are sent in increasing order of position!!
void moveUpSegment(Eigen::PermutationMatrix<Eigen::Dynamic>& perm, int& perm_index, const int position, const int size) {
	std::cout << "perm before: " << perm.indices().transpose() << "; perm_index=" << perm_index << "; position-perm_index=" << position-perm_index << std::endl;
	Eigen::VectorXi targetSegment = perm.indices().segment(position,size);
	Eigen::VectorXi segmentToShift = perm.indices().segment(perm_index,position-perm_index); //todo Copying this a well since the block incrementally overwrites the previous portion??
	perm.indices().segment(perm_index+size,position-perm_index) = segmentToShift;
	std::cout << "targetSegment: " << targetSegment.transpose() << std::endl;
	std::cout << "perm middle: " << perm.indices().transpose() << std::endl;
	perm.indices().segment(perm_index,size) = targetSegment;
	perm_index += size;
}

//Eigen::PermutationMatrix<Eigen::Dynamic> getPermutation(int dim, std::vector<std::pair<int,int>> segmentPositionAndSize) {
//	Eigen::PermutationMatrix<Eigen::Dynamic> perm(dim);
//	perm.indices().setConstant(-1);
//
//	std::cout << "Before sort -- " << std::endl;
//	for(auto& s: segmentPositionAndSize) {
//		std::cout << "position: " << s.first << ", size: " << s.second << std::endl;
//	}
//
//	//Sort the positions in ascending order
//	std::sort(segmentPositionAndSize.begin(), segmentPositionAndSize.end());
//
//	std::cout << "After sort -- " << std::endl;
//	for(auto& s: segmentPositionAndSize) {
//		std::cout << "position: " << s.first << ", size: " << s.second << std::endl;
//	}
//
////	int perm_index = 0;
////	for(auto& s: segmentPositionAndSize) {
////		moveUpSegment(perm, perm_index, s.first, s.second);
////	}
//
//	return perm;
//}

Eigen::PermutationMatrix<Eigen::Dynamic> getPermutation(const int dim, const std::vector<std::pair<int,int>>& segmentPositionAndSize) {
	Eigen::PermutationMatrix<Eigen::Dynamic> perm(dim);
	perm.indices().setConstant(-1);

	//Put the target section at the front
	int index = 0;
	for(auto& s: segmentPositionAndSize) {
		for(int i=0; i<s.second; ++i) {
			perm.indices()[s.first+i] = index;
			++index;
		}
	}

	//Everything else goes to the back in the same order
	for (int i=0; i<dim; ++i) {
		if (perm.indices()[i] < 0) {
			perm.indices()[i] = index;
			++index;
		}
	}

	return perm;
}

void reorderNormalEquations(Eigen::MatrixXd& Hstar, Eigen::VectorXd& bstar, const std::vector<std::pair<int,int>>& segmentPositionAndSize) {
	Eigen::PermutationMatrix<Eigen::Dynamic> perm = getPermutation(Hstar.rows(), segmentPositionAndSize);
//std::cout << "perm: " << perm.indices().transpose() << std::endl;
	Hstar = perm * Hstar * perm.transpose();
	bstar = perm * bstar;
}

int main() {
//	int dim = 7;
//	Eigen::PermutationMatrix<Eigen::Dynamic> perm(dim);
//	perm.setIdentity();
//	std::cout << "perm: " << perm.indices().transpose() << std::endl;
//
//	int perm_index = 0;
////	Eigen::PermutationMatrix<Eigen::Dynamic> perm_(dim);
////
////	int position, size;
////
////	//2,3 to front
////	position = 2;
////	size = 2;
////
////	//Move desired segment to front
////	perm_.indices().segment(perm_index,size) = perm.indices().segment(position,size);
////	//Then the segment previously preceding
////	perm_.indices().segment(perm_index+size,position) = perm.indices().segment(0,position);
////	//The the segment following
////	perm_.indices().tail(dim-position-size) = perm.indices().tail(dim-position-size);
//
//	moveUpSegment(perm, perm_index, 2, 2);
//	std::cout << "perm: " << perm.indices().transpose() << std::endl;
//	moveUpSegment(perm, perm_index, 5, 2);
//	std::cout << "perm: " << perm.indices().transpose() << std::endl;


	std::vector<std::pair<int,int>> segmentPositionAndSize;
	segmentPositionAndSize.push_back(std::make_pair(6,1));
	segmentPositionAndSize.push_back(std::make_pair(2,2));
//	segmentPositionAndSize.push_back(std::make_pair(7,3));
	segmentPositionAndSize.push_back(std::make_pair(4,2));

//	Eigen::PermutationMatrix<Eigen::Dynamic> perm = getPermutation(10, segmentPositionAndSize);
//	std::cout << "perm: " << perm.indices().transpose() << std::endl;

	Eigen::MatrixXd test(10,10);
	test.setOnes();
	Eigen::VectorXd mult(10);
	mult << sqrt(0), sqrt(1),sqrt(2),sqrt(3),sqrt(4),sqrt(5),sqrt(6),sqrt(7),sqrt(8),sqrt(9);
	test = mult * test * mult.transpose();
	std::cout << "test matrix: \n" << test << std::endl;
	Eigen::VectorXd bstar(10);
	bstar << 0,1,2,3,4,5,6,7,8,9;

	reorderNormalEquations(test, bstar, segmentPositionAndSize);

//	test = perm * test * perm.transpose();
	std::cout << "out: \n" << test << std::endl;
	std::cout << "bstar: " << bstar.transpose() << std::endl;
	return 0;
}


