classdef StartGate
    methods (Static)
        function isReady = findTask(state, objects)
            % ready function

            % temporary bypass for testing:
            isReady = true;
        end
        function [goal, isComplete, memory] = autonomy(state, objects, memory)
            % autonomy function

            % temporary bypass for testing:
            % (should only print once)
            disp("startgate autonomy test")
            goal = [];
            isComplete = true;
        end
    end
end