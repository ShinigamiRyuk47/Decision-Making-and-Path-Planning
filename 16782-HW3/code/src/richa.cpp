#include <iostream>
#include <fstream>
// #include <boost/functional/hash.hpp>
#include <regex>
#include <unordered_set>
#include <set>
#include <list>
#include <unordered_map>
#include <algorithm>
#include <stdexcept>
#include <queue>
#include <functional>
#include <memory>
#include <chrono>


#define SYMBOLS 0
#define INITIAL 1
#define GOAL 2
#define ACTIONS 3
#define ACTION_DEFINITION 4
#define ACTION_PRECONDITION 5
#define ACTION_EFFECT 6
#ifndef ENVS_DIR
#define ENVS_DIR "../envs"
#endif
class GroundedCondition;
class Condition;
class GroundedAction;
class Action;
class Env;

using namespace std;

bool print_status = true;


class GroundedCondition
{
    string predicate;
    list<string> arg_values;
    bool truth = true;

public:
    GroundedCondition(const string &predicate, const list<string> &arg_values, bool truth = true)
    {
        this->predicate = predicate;
        this->truth = truth;  // fixed
        for (const string& l : arg_values)
        {
            this->arg_values.push_back(l);
        }
    }

    GroundedCondition(const GroundedCondition& gc)
    {
        this->predicate = gc.predicate;
        this->truth = gc.truth;  // fixed
        for (const string& l : gc.arg_values)
        {
            this->arg_values.push_back(l);
        }
    }

    string get_predicate() const
    {
        return this->predicate;
    }
    list<string> get_arg_values() const
    {
        return this->arg_values;
    }

    bool get_truth() const
    {
        return this->truth;
    }

    friend ostream& operator<<(ostream& os, const GroundedCondition& pred)
    {
        os << pred.toString() << " ";
        return os;
    }

    bool operator==(const GroundedCondition& rhs) const
    {
        if (this->predicate != rhs.predicate || this->arg_values.size() != rhs.arg_values.size())
            return false;

        auto lhs_it = this->arg_values.begin();
        auto rhs_it = rhs.arg_values.begin();

        while (lhs_it != this->arg_values.end() && rhs_it != rhs.arg_values.end())
        {
            if (*lhs_it != *rhs_it)
                return false;
            ++lhs_it;
            ++rhs_it;
        }

        if (this->truth != rhs.get_truth()) // fixed
            return false;

        return true;
    }

    string toString() const
    {
        string temp;
        temp += this->predicate;
        temp += "(";
        for (const string& l : this->arg_values)
        {
            temp += l + ",";
        }
        temp = temp.substr(0, temp.length() - 1);
        temp += ")";
        return temp;
    }
};

struct GroundedConditionComparator
{
    bool operator()(const GroundedCondition& lhs, const GroundedCondition& rhs) const
    {
        return lhs == rhs;
    }
};

struct GroundedConditionHasher
{
    size_t operator()(const GroundedCondition& gcond) const
    {
        return hash<string>{}(gcond.toString());
    }
};

class Condition
{
    string predicate;
    list<string> args;
    bool truth;

public:
    Condition(const string &pred, const list<string>& args, const bool truth)
    {
        this->predicate = pred;
        this->truth = truth;
        for (const string& ar : args)
        {
            this->args.push_back(ar);
        }
    }

    string get_predicate() const
    {
        return this->predicate;
    }

    list<string> get_args() const
    {
        return this->args;
    }

    bool get_truth() const
    {
        return this->truth;
    }

    friend ostream& operator<<(ostream& os, const Condition& cond)
    {
        os << cond.toString() << " ";
        return os;
    }

    bool operator==(const Condition& rhs) const // fixed
    {

        if (this->predicate != rhs.predicate || this->args.size() != rhs.args.size())
            return false;

        auto lhs_it = this->args.begin();
        auto rhs_it = rhs.args.begin();

        while (lhs_it != this->args.end() && rhs_it != rhs.args.end())
        {
            if (*lhs_it != *rhs_it)
                return false;
            ++lhs_it;
            ++rhs_it;
        }

        if (this->truth != rhs.get_truth())
            return false;

        return true;
    }

    string toString() const
    {
        string temp;
        if (!this->truth)
            temp += "!";
        temp += this->predicate;
        temp += "(";
        for (const string& l : this->args)
        {
            temp += l + ",";
        }
        temp = temp.substr(0, temp.length() - 1);
        temp += ")";
        return temp;
    }
};

struct ConditionComparator
{
    bool operator()(const Condition& lhs, const Condition& rhs) const
    {
        return lhs == rhs;
    }
};

struct ConditionHasher
{
    size_t operator()(const Condition& cond) const
    {
        return hash<string>{}(cond.toString());
    }
};

class Action
{
    string name;
    list<string> args;
    unordered_set<Condition, ConditionHasher, ConditionComparator> preconditions;
    unordered_set<Condition, ConditionHasher, ConditionComparator> effects;

public:
    Action(const string &name, const list<string>& args,
           const unordered_set<Condition, ConditionHasher, ConditionComparator>& preconditions,
           const unordered_set<Condition, ConditionHasher, ConditionComparator>& effects)
    {
        this->name = name;
        for (const string& l : args)
        {
            this->args.push_back(l);
        }
        for (const Condition& pc : preconditions)
        {
            this->preconditions.insert(pc);
        }
        for (const Condition& pc : effects)
        {
            this->effects.insert(pc);
        }
    }
    string get_name() const
    {
        return this->name;
    }
    list<string> get_args() const
    {
        return this->args;
    }
    unordered_set<Condition, ConditionHasher, ConditionComparator> get_preconditions() const
    {
        return this->preconditions;
    }
    unordered_set<Condition, ConditionHasher, ConditionComparator> get_effects() const
    {
        return this->effects;
    }

    bool operator==(const Action& rhs) const
    {
        if (this->get_name() != rhs.get_name() || this->get_args().size() != rhs.get_args().size())
            return false;

        return true;
    }

    friend ostream& operator<<(ostream& os, const Action& ac)
    {
        os << ac.toString() << endl;
        os << "Precondition: ";
        for (const Condition& precond : ac.get_preconditions())
            os << precond;
        os << endl;
        os << "Effect: ";
        for (const Condition& effect : ac.get_effects())
            os << effect;
        os << endl;
        return os;
    }

    string toString() const
    {
        string temp;
        temp += this->get_name();
        temp += "(";
        for (const string& l : this->get_args())
        {
            temp += l + ",";
        }
        temp = temp.substr(0, temp.length() - 1);
        temp += ")";
        return temp;
    }
};

struct ActionComparator
{
    bool operator()(const Action& lhs, const Action& rhs) const
    {
        return lhs == rhs;
    }
};

struct ActionHasher
{
    size_t operator()(const Action& ac) const
    {
        return hash<string>{}(ac.get_name());
    }
};

class Env
{
    unordered_set<GroundedCondition, GroundedConditionHasher, GroundedConditionComparator> initial_conditions;  
    unordered_set<GroundedCondition, GroundedConditionHasher, GroundedConditionComparator> goal_conditions;
    unordered_set<Action, ActionHasher, ActionComparator> actions;
    unordered_set<string> symbols;

public:
    void remove_initial_condition(const GroundedCondition& gc)
    {
        this->initial_conditions.erase(gc);
    }
    void add_initial_condition(const GroundedCondition& gc)
    {
        this->initial_conditions.insert(gc);
    }
    void add_goal_condition(const GroundedCondition& gc)
    {
        this->goal_conditions.insert(gc);
    }
    void remove_goal_condition(const GroundedCondition& gc)
    {
        this->goal_conditions.erase(gc);
    }
    void add_symbol(const string& symbol)
    {
        symbols.insert(symbol);
    }
    void add_symbols(const list<string>& symbols)
    {
        for (const string& l : symbols)
            this->symbols.insert(l);
    }
    void add_action(const Action& action)
    {
        this->actions.insert(action);
    }

    Action get_action(const string& name) const {
        for (Action a : this->actions)
        {
            if (a.get_name() == name)
                return a;
        }
        throw runtime_error("Action " + name + " not found!");
    }

    unordered_set<string> get_symbols() const
    {
        return this->symbols;
    }

    friend ostream& operator<<(ostream& os, const Env& w)
    {
        os << "***** Environment *****" << endl << endl;
        os << "Symbols: ";
        for (const string& s : w.get_symbols())
            os << s + ",";
        os << endl;
        os << "Initial conditions: ";
        for (const GroundedCondition& s : w.initial_conditions)
            os << s;
        os << endl;
        os << "Goal conditions: ";
        for (const GroundedCondition& g : w.goal_conditions)
            os << g;
        os << endl;
        os << "Actions:" << endl;
        for (const Action& g : w.actions)
            os << g << endl;
        cout << "***** Environment Created! *****" << endl;
        return os;
    }

    // add getters
    auto get_initial_conditions() const
    {
        return this->initial_conditions;
    }
    auto get_goal_conditions() const
    {
        return this->goal_conditions;
    }
    auto get_actions() const
    {
        return this->actions;
    }
};

class GroundedAction
{
    string name;
    list<string> arg_values;

public:
    GroundedAction(const string &name, const list<string>& arg_values)
    {
        this->name = name;
        for (const string& ar : arg_values)
        {
            this->arg_values.push_back(ar);
        }
    }

    string get_name() const
    {
        return this->name;
    }

    list<string> get_arg_values() const
    {
        return this->arg_values;
    }

    bool operator==(const GroundedAction& rhs) const
    {
        if (this->name != rhs.name || this->arg_values.size() != rhs.arg_values.size())
            return false;

        auto lhs_it = this->arg_values.begin();
        auto rhs_it = rhs.arg_values.begin();

        while (lhs_it != this->arg_values.end() && rhs_it != rhs.arg_values.end())
        {
            if (*lhs_it != *rhs_it)
                return false;
            ++lhs_it;
            ++rhs_it;
        }
        return true;
    }

    friend ostream& operator<<(ostream& os, const GroundedAction& gac)
    {
        os << gac.toString() << " ";
        return os;
    }

    string toString() const
    {
        string temp;
        temp += this->name;
        temp += "(";
        for (const string& l : this->arg_values)
        {
            temp += l + ",";
        }
        temp = temp.substr(0, temp.length() - 1);
        temp += ")";
        return temp;
    }
};

list<string> parse_symbols(string symbols_str)
{
    list<string> symbols;
    size_t pos = 0;
    string delimiter = ",";
    while ((pos = symbols_str.find(delimiter)) != string::npos)
    {
        string symbol = symbols_str.substr(0, pos);
        symbols_str.erase(0, pos + delimiter.length());
        symbols.push_back(symbol);
    }
    symbols.push_back(symbols_str);
    return symbols;
}

Env* create_env(char* filename)
{
    ifstream input_file(filename);
    Env* env = new Env();
    regex symbolStateRegex("symbols:", regex::icase);
    regex symbolRegex("([a-zA-Z0-9_, ]+) *");
    regex initialConditionRegex("initialconditions:(.*)", regex::icase);
    regex conditionRegex("(!?[A-Z][a-zA-Z_]*) *\\( *([a-zA-Z0-9_, ]+) *\\)");
    regex goalConditionRegex("goalconditions:(.*)", regex::icase);
    regex actionRegex("actions:", regex::icase);
    regex precondRegex("preconditions:(.*)", regex::icase);
    regex effectRegex("effects:(.*)", regex::icase);
    int parser = SYMBOLS;

    unordered_set<Condition, ConditionHasher, ConditionComparator> preconditions;
    unordered_set<Condition, ConditionHasher, ConditionComparator> effects;
    string action_name;
    string action_args;

    string line;
    if (input_file.is_open())
    {
        while (getline(input_file, line))
        {
            string::iterator end_pos = remove(line.begin(), line.end(), ' ');
            line.erase(end_pos, line.end());

            if (line.empty())
                continue;

            if (parser == SYMBOLS)
            {
                smatch results;
                if (regex_search(line, results, symbolStateRegex))
                {
                    line = line.substr(8);
                    sregex_token_iterator iter(line.begin(), line.end(), symbolRegex, 0);
                    sregex_token_iterator end;

                    env->add_symbols(parse_symbols(iter->str()));  // fixed

                    parser = INITIAL;
                }
                else
                {
                    cout << "Symbols are not specified correctly." << endl;
                    throw;
                }
            }
            else if (parser == INITIAL)
            {
                const char* line_c = line.c_str();
                if (regex_match(line_c, initialConditionRegex))
                {
                    const std::vector<int> submatches = { 1, 2 };
                    sregex_token_iterator iter(
                        line.begin(), line.end(), conditionRegex, submatches);
                    sregex_token_iterator end;

                    while (iter != end)
                    {
                        // name
                        string predicate = iter->str();
                        iter++;
                        // args
                        string args = iter->str();
                        iter++;

                        if (predicate[0] == '!')
                        {
                            env->remove_initial_condition(
                                GroundedCondition(predicate.substr(1), parse_symbols(args)));
                        }
                        else
                        {
                            env->add_initial_condition(
                                GroundedCondition(predicate, parse_symbols(args)));
                        }
                    }

                    parser = GOAL;
                }
                else
                {
                    cout << "Initial conditions not specified correctly." << endl;
                    throw;
                }
            }
            else if (parser == GOAL)
            {
                const char* line_c = line.c_str();
                if (regex_match(line_c, goalConditionRegex))
                {
                    const std::vector<int> submatches = { 1, 2 };
                    sregex_token_iterator iter(
                        line.begin(), line.end(), conditionRegex, submatches);
                    sregex_token_iterator end;

                    while (iter != end)
                    {
                        // name
                        string predicate = iter->str();
                        iter++;
                        // args
                        string args = iter->str();
                        iter++;

                        if (predicate[0] == '!')
                        {
                            env->remove_goal_condition(
                                GroundedCondition(predicate.substr(1), parse_symbols(args)));
                        }
                        else
                        {
                            env->add_goal_condition(
                                GroundedCondition(predicate, parse_symbols(args)));
                        }
                    }

                    parser = ACTIONS;
                }
                else
                {
                    cout << "Goal conditions not specified correctly." << endl;
                    throw;
                }
            }
            else if (parser == ACTIONS)
            {
                const char* line_c = line.c_str();
                if (regex_match(line_c, actionRegex))
                {
                    parser = ACTION_DEFINITION;
                }
                else
                {
                    cout << "Actions not specified correctly." << endl;
                    throw;
                }
            }
            else if (parser == ACTION_DEFINITION)
            {
                const char* line_c = line.c_str();
                if (regex_match(line_c, conditionRegex))
                {
                    const std::vector<int> submatches = { 1, 2 };
                    sregex_token_iterator iter(
                        line.begin(), line.end(), conditionRegex, submatches);
                    sregex_token_iterator end;
                    // name
                    action_name = iter->str();
                    iter++;
                    // args
                    action_args = iter->str();
                    iter++;

                    parser = ACTION_PRECONDITION;
                }
                else
                {
                    cout << "Action not specified correctly." << endl;
                    throw;
                }
            }
            else if (parser == ACTION_PRECONDITION)
            {
                const char* line_c = line.c_str();
                if (regex_match(line_c, precondRegex))
                {
                    const std::vector<int> submatches = { 1, 2 };
                    sregex_token_iterator iter(
                        line.begin(), line.end(), conditionRegex, submatches);
                    sregex_token_iterator end;

                    while (iter != end)
                    {
                        // name
                        string predicate = iter->str();
                        iter++;
                        // args
                        string args = iter->str();
                        iter++;

                        bool truth;

                        if (predicate[0] == '!')
                        {
                            predicate = predicate.substr(1);
                            truth = false;
                        }
                        else
                        {
                            truth = true;
                        }

                        Condition precond(predicate, parse_symbols(args), truth);
                        preconditions.insert(precond);
                    }

                    parser = ACTION_EFFECT;
                }
                else
                {
                    cout << "Precondition not specified correctly." << endl;
                    throw;
                }
            }
            else if (parser == ACTION_EFFECT)
            {
                const char* line_c = line.c_str();
                if (regex_match(line_c, effectRegex))
                {
                    const std::vector<int> submatches = { 1, 2 };
                    sregex_token_iterator iter(
                        line.begin(), line.end(), conditionRegex, submatches);
                    sregex_token_iterator end;

                    while (iter != end)
                    {
                        // name
                        string predicate = iter->str();
                        iter++;
                        // args
                        string args = iter->str();
                        iter++;

                        bool truth;

                        if (predicate[0] == '!')
                        {
                            predicate = predicate.substr(1);
                            truth = false;
                        }
                        else
                        {
                            truth = true;
                        }

                        Condition effect(predicate, parse_symbols(args), truth);
                        effects.insert(effect);
                    }

                    env->add_action(
                        Action(action_name, parse_symbols(action_args), preconditions, effects));

                    preconditions.clear();
                    effects.clear();
                    parser = ACTION_DEFINITION;
                }
                else
                {
                    cout << "Effects not specified correctly." << endl;
                    throw;
                }
            }
        }
        input_file.close();
    }

    else
        cout << "Unable to open file";

    return env;
}


typedef unordered_set<GroundedCondition, GroundedConditionHasher, GroundedConditionComparator> Literals;

// functions //

// State 
struct State{
    Literals state_literals; // set of conditions
    int g;             // cost
    int h;             // heuristic
    int f;             // total cost
    GroundedAction Action;     // action that got us to the current state
    shared_ptr<State> Parent; // maybe needed for A*

    State() : g(0), h(0), f(0), Action(GroundedAction("", {})), Parent(nullptr) {}

    State(Literals state_literals, int g = 0, int h = 0, GroundedAction action = GroundedAction("", {}), shared_ptr<State> parent = nullptr)
        : state_literals(state_literals), g(g), h(h), f(g+h), Action(action), Parent(parent) {}

    bool operator>(const State& other) const {
        return this->f > other.f;
    }

};

// for A* 
int calculateHeuristic(const Literals& current_literals, const Literals& goal_literals){
    // figure out how to write h
    int h = 0;
    for (const auto& goal_literal : goal_literals){
        if (current_literals.find(goal_literal) == current_literals.end()){
            h++;
        }
    }
    return h;
}; 


// TODO: checking if current state is the goal state
bool reachedGoal(const Literals& current_literals, const Literals& goal_literals){
    // huh????
    for (const auto& goal_literal : goal_literals){
        if (current_literals.find(goal_literal) == current_literals.end() || !current_literals.find(goal_literal)->get_truth()){
            return false;
        }
    }
    return true;
}; 

// TODO: symbol combinations 
std::vector<list<string>> getSymbolCombinations(size_t no_of_args, unordered_set<std::string>& list_of_symbols){
    // fully gpt-ed, need to go through it 
    vector<list<string>> combinations;  // To store all generated combinations
    list<string> current;               // Current combination being built

    function<void(size_t)> generate = [&](size_t depth) {
        // Base case: if we've reached the desired depth, store the current combination
        if (depth == no_of_args) {
            combinations.push_back(current);
            return;
        }

        // Recursive case: for each symbol, add it to the current combination, recurse, and backtrack
        for (const auto& symbol : list_of_symbols) {
            current.push_back(symbol);      // Add symbol to the current combination
            generate(depth + 1);            // Recurse to the next level
            current.pop_back();             // Remove symbol to backtrack
        }
    };

    // Start generating combinations from depth 0
    generate(0);

    return combinations;
};


// TODO: checking if precond of an action are a subset of the current state
bool validPrecond(const State& current, const Action& action, const list<string>& symbols) {
    // cout << "Validating preconditions for action: " << action.get_name() << " with symbols: ";
    // for (const auto& symbol : symbols) {
    //     cout << symbol << " ";
    // }
    // cout << endl;

    // Map symbols to the action's arguments
    unordered_map<string, string> variable_mapping;
    auto symbol_it = symbols.begin();
    for (const auto& arg : action.get_args()) {
        if (symbol_it == symbols.end()) {
            cout << "Error: Not enough symbols to map to action arguments for: " << action.get_name() << endl;
            return false;
        }
        variable_mapping[arg] = *symbol_it;
        ++symbol_it;
    }

    // Validate each precondition
    for (const auto& precond : action.get_preconditions()) {
        list<string> specific_args;

        for (const auto& arg : precond.get_args()) {
            // Replace variable with grounded value
            if (variable_mapping.find(arg) != variable_mapping.end()) {
                specific_args.push_back(variable_mapping[arg]);
            } else {
                specific_args.push_back(arg);  // Keep as-is if no mapping
            }
        }

        GroundedCondition grounded_precond(precond.get_predicate(), specific_args, precond.get_truth());
        //cout << "Checking grounded precondition: " << grounded_precond << endl;

        // Check if the grounded precondition exists in the current state
        if (current.state_literals.find(grounded_precond) == current.state_literals.end()) {
           // cout << "Precondition not satisfied: " << grounded_precond << endl;
            return false;
        }
    }

    return true;
}



// TODO: apply effects on the current state to generate the new one 
State applyEffects(const State& current, const Action& action, const list<string>& symbols) {
    Literals new_literals = current.state_literals;

    // Map arguments in the action to grounded values
    unordered_map<string, string> variable_mapping;
    auto symbol_it = symbols.begin();
    for (const auto& arg : action.get_args()) {
        variable_mapping[arg] = *symbol_it++;
    }

    // Apply the effects
    for (const auto& effect : action.get_effects()) {
        list<string> grounded_args;
        for (const auto& arg : effect.get_args()) {
            grounded_args.push_back(variable_mapping.count(arg) ? variable_mapping[arg] : arg);
        }

        GroundedCondition grounded_effect(effect.get_predicate(), grounded_args);

        if (effect.get_truth()) {
            // Add or update the condition as true
            new_literals.insert(GroundedCondition(grounded_effect.get_predicate(), grounded_args, true));
            
        } else {
            new_literals.erase(GroundedCondition(grounded_effect.get_predicate(), grounded_args, true)); 
        }
    }

   
    GroundedAction new_action(action.get_name(), symbols);
    State new_state(new_literals, current.g, current.h, new_action, make_shared<State>(current));

    return new_state;
}




// iterate through all actions with all symbols in the given env
std::vector<State> getSuccessor(const State& current, const Env& env){
    std::vector<State> successors; 

    // get all the actions in the env
    auto actions = env.get_actions(); 
    
    // get all the symbols in the env
    unordered_set<string> list_of_symbols = env.get_symbols();

    // iterate through all
    for (const auto& action : actions){
        // cout << "Checking action: " << action.get_name() << endl;
        // get the number of symbols in the action
        size_t no_of_args = action.get_args().size(); 
        // generate combinations of symbols based on no. of arg
        auto symbol_combinations = getSymbolCombinations(no_of_args, list_of_symbols); 
        // cout << "Symbol combinations for action " << action.get_name() << ": " << symbol_combinations.size() << endl;

        // iterate through all symbol combinatn
        for (const auto& symbols : symbol_combinations){
            // check if the action is valid based on pre conditions
            if (validPrecond(current, action, symbols)){
                // cout << "Preconditions valid for action " << action.get_name() << " with symbols: "; 
                //  // Print the symbols list
                // for (const auto& symbol : symbols) {
                //     cout << symbol << " ";
                // }
                // cout << endl;
                State successor = applyEffects(current, action, symbols);
                successors.push_back(successor);

            };
        };

    }; 

    return successors;

};

// Custom hasher for closedList
struct LiteralsHasher {
    size_t operator()(const Literals& literals) const {
        size_t seed = 0;
        for (const auto& literal : literals) {
            seed ^= GroundedConditionHasher{}(literal) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        }
        return seed;
    }
};

// Custom comparator for closedList
struct LiteralsComparator {
    bool operator()(const Literals& lhs, const Literals& rhs) const {
        if (lhs.size() != rhs.size()) {
            return false;
        }
        for (const auto& lit : lhs) {
            if (rhs.find(lit) == rhs.end()) {
                return false;
            }
        }
        return true;
    }
};


list<GroundedAction> planner(Env* env)
{
    //////////////////////////////////////////
    ///// TODO: INSERT YOUR PLANNER HERE /////
    //////////////////////////////////////////
    auto st = chrono::high_resolution_clock::now();
    list<GroundedAction> actions;

    //priority_queue<State, vector<State>, greater<State>> openList; 
    auto cmp = [](const shared_ptr<State>& left, const shared_ptr<State>& right) {
        return left->f > right->f; // Min-heap based on f-value
    };

    priority_queue<shared_ptr<State>, vector<shared_ptr<State>>, decltype(cmp)> openList(cmp);

    unordered_map<Literals, shared_ptr<State>, LiteralsHasher, LiteralsComparator > openListMap;
    unordered_set<Literals, LiteralsHasher, LiteralsComparator > closedList; 

    // initialize 
    Literals goal_literals = env->get_goal_conditions(); 
    int h = calculateHeuristic(env->get_initial_conditions(), goal_literals);
    auto start = make_shared<State>(env->get_initial_conditions(), 0, h, GroundedAction("StartAction", list<string>()), nullptr);

    
    openList.push(start); 
    openListMap[start->state_literals] = start;

    int count = 0; 

    while (!openList.empty()){

        auto current = openList.top();
        openList.pop();

        // Check if the popped node is outdated
        // auto it = openListMap.find(current->state_literals);
        // if (it == openListMap.end() || it->second != current) {
        //     continue; // Skip outdated node
        // }

        openListMap.erase(current->state_literals);

        //cout << "Current state f-value: " << current.f << " (g: " << current.g << ", h: " << current.h << ")" << endl;
        
        // // Debugging output
        // cout << "\nIteration " << count << ":" << endl;
        // cout << "Current state f-value: " << current->f 
        //      << " (g: " << current->g << ", h: " << current->h << ")" << endl;
        // cout << "Open list size: " << openList.size() << endl;
        // cout << "Closed list size: " << closedList.size() << endl;
        // cout << "Open List Map size " << openListMap.size() << endl; 

        cout << "Open List Map: " << endl;
        // for (const auto& entry : openListMap) {
        //     // Print the key (Literals)
        //     cout << "Literals (Key): " << endl;
        //     for (const auto& literal : entry.first) {
        //         cout << literal << endl; // Assumes GroundedCondition has an appropriate `operator<<`
        //     }

        //     // Print the value (shared_ptr<State>)
        //     cout << "State (Value): " << endl;
        //     const auto& state = entry.second;
        //     cout << "g: " << state->g << ", h: " << state->h << ", f: " << state->f << endl;
        //     cout << "Action: " << state->Action << endl; // Assumes GroundedAction has an appropriate `operator<<`
        // }
        // cout << "***************************************************************" << endl; 
            

        if (reachedGoal(current->state_literals, goal_literals)){
            cout << "Goal Reached" << endl; 
            auto temp = current;
            while (temp->Parent != nullptr) {  
                
                actions.push_front(temp->Action);   
                // cout << "Action added to plan: " << temp->Action.toString() << endl; 
                temp = temp->Parent;
            } 
            break;
        }
 

        std::vector<State> successors = getSuccessor(*current, *env);
        cout << "Number of successors generated: " << successors.size() << endl;

        for (State& successor : successors){

            successor.g = current->g + 1; // Assuming unit cost for actions
            successor.h = calculateHeuristic(successor.state_literals, goal_literals);
            successor.f = successor.g + successor.h;

            if (closedList.find(successor.state_literals) != closedList.end()) {
                continue; 
            }

            cout << "successors: " << endl; 
            for (auto x : successor.state_literals){
                cout << x << endl; 
            }

            if (openListMap.find(successor.state_literals) != openListMap.end()) {
                auto existingNode = openListMap[successor.state_literals];
                cout << "Present in Open" << endl; 
                if (successor.g < existingNode->g) {

                    existingNode->g = successor.g ;  
                    existingNode->h = successor.h;
                    existingNode->f = successor.f;
                    existingNode->Parent = current;
                    existingNode->Action = successor.Action; 
                   

                    // openListMap[successor.state_literals] = existingNode;
                    openList.push(existingNode);
                    openListMap[successor.state_literals] = make_shared<State>(successor);

                    // cout << "Updated node added to open list with f-value: " << successor.f 
                    // << " (g: " << successor.g << ", h: " << successor.h << ")" << endl;
                }
            
            } else {
                // cout << "Not present in open" << endl; 

            
                auto newNode = make_shared<State>(successor.state_literals, successor.g, successor.h, successor.Action, current);
                openList.push(newNode);
                openListMap[successor.state_literals] = newNode;

                // cout << "New successor added to open list with f-value: " << successor.f
                //      << " (g: " << successor.g << ", h: " << successor.h << ")" << endl;
                
            }

        }
        closedList.insert(current->state_literals);

    }
        
    // cout << "Goal not reachable from initial state." << endl;
    // return {};
    auto end = std::chrono::high_resolution_clock::now();
    auto duration_sec = std::chrono::duration_cast<std::chrono::seconds>(end - st).count();
    if (duration_sec > 0){
        cout << "Time taken: " << duration_sec << " seconds" << endl;
    }
    else {
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - st).count();
        cout << "Time taken: " << duration_ms << " milliseconds" << endl;
    }

    return actions;
}


int main(int argc, char* argv[])
{
    // DO NOT CHANGE THIS FUNCTION
    char* env_file = static_cast<char *>("example.txt");
    if (argc > 1)
        env_file = argv[1];
    std::string envsDirPath = ENVS_DIR;
    char* filename = new char[envsDirPath.length() + strlen(env_file) + 2];
    strcpy(filename, envsDirPath.c_str());
    strcat(filename, "/");
    strcat(filename, env_file);

    cout << "Environment: " << filename << endl;
    Env* env = create_env(filename);
    if (print_status)
    {
        cout << *env;
    }

    list<GroundedAction> actions = planner(env);

    cout << "\nPlan: " << endl;
    for (const GroundedAction& gac : actions)
    {
        cout << gac << endl;
    }

    delete env;
    return 0;
}

