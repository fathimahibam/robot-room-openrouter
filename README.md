# Robot room with OpenRouter

Requires the same ROS Jazzy and ~/robot_ws/ai_env setup as the earlier room bundle.

In Ubuntu, enter your OpenRouter key privately

    read -r -s -p 'OpenRouter key: ' OPENROUTER_API_KEY
    export OPENROUTER_API_KEY
    echo

Launch

    bash ~/robot_ws/robot_room_openrouter/run.sh --openrouter

The console should show Mode: OpenRouter free. Enter a command such as find a chair.
The planner sends the instruction to openrouter/free and validates the returned target list.
It prints Waiting for OpenRouter while requesting a plan. Requests time out after 45 seconds.
The free router may be rate limited or unavailable. Type stop to stop movement and quit to exit.

Navigation uses the known room map and range data. Camera processing runs separately.
No Ollama installation or OpenAI key is required for this mode.
