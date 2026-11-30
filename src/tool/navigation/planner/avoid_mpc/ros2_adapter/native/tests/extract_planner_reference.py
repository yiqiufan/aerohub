"""Extract locked upstream method bodies verbatim for offline parity only."""
from pathlib import Path
import sys
source=Path(sys.argv[1]).read_text()
methods=['void AvoidanceStateMachine::InitCircleState()',
         'void AvoidanceStateMachine::GetInitPath()',
         'bool AvoidanceStateMachine::ProcessWaypoints(',
         'std::vector<double>\nAvoidanceStateMachine::GetRefStates(',
         'bool AvoidanceStateMachine::PlanWapionts()']
out=[]
for signature in methods:
    start=source.index(signature); end=source.index('{',start)+1; level=1
    while level:
        level+=(source[end]=='{')-(source[end]=='}');end+=1
    out.append(source[start:end])
Path(sys.argv[2]).write_text('\n\n'.join(out)+'\n')
