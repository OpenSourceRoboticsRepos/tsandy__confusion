/*
 * permutationTest.cpp
 *
 *  Created on: Jul 27, 2018
 *      Author: tim
 */

#include <iostream>
#include <Eigen/Core>


int main() {
	Eigen::PermutationMatrix<Eigen::Dynamic> perm(5);
	std::cout << "perm: " << perm.indices() << std::endl;
	return 0;
}


