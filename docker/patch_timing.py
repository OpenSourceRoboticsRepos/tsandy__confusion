"""Insert a timing print into the container copy of TagTrackerRos::runEstimator."""
import sys
p = sys.argv[1]
s = open(p).read()
anchor = "    double t_iter = (t_end - t_start).toSec();\n"
assert anchor in s, "anchor not found"
add = anchor + ('    std::cout << "[timing] states=" << conFusor_.numStates()\n'
                '              << " t_update=" << t_iter << std::endl;\n')
s = s.replace(anchor, add, 1)
open(p, "w").write(s)
print("patched", p)
