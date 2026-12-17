#include <bits/stdc++.h>

using namespace std;

const int S = 0;
const int TOTAL = 5;

struct Label
{
    int node;
    double reduced_cost;
    double time_consumed;

    bool operator>(const Label &a) const
    {
        if (this->reduced_cost != a.reduced_cost)
        {
            return this->reduced_cost > a.reduced_cost;
        }
        return this->time_consumed > a.time_consumed;
    }
    Label *prefix;
    bool ativo = true;
};

struct Tuple
{
    int no;
    double reduced_cost;
    double time;
};

struct CompareLabelPtr
{
    bool operator()(const Label *a, const Label *b) const
    {
        return *a > *b;
    }
};

vector<vector<Tuple>> adj;
vector<deque<Label>> rotulos;
const double maxTime = 14.0f;


void tDominaOuDominado(int v, Label &T)
{
    for(Label& Q : rotulos[v])
    {
        if(!Q.ativo) continue;

        if(T.reduced_cost == Q.reduced_cost && T.time_consumed == Q.time_consumed)
        {
            T.ativo = false;
        }
        else if(T.reduced_cost <= Q.reduced_cost && T.time_consumed <= Q.time_consumed)
        {
            Q.ativo = false;
        }
        else if(T.reduced_cost >= Q.reduced_cost && T.time_consumed >= Q.time_consumed)
        {
            T.ativo = false;
        }
    }
}

bool elementaryPath(Label &T)
{
    vector<bool> visitados(TOTAL);
    Label *aux = &T;
    while(aux != nullptr) 
    {
        if(visitados[aux->node]) return false;
        visitados[aux->node] = true;
        aux = aux->prefix;
    }
    return true;
}

int main()
{

    priority_queue<Label*, vector<Label*>, CompareLabelPtr> unprocessed;
    priority_queue<Label*, vector<Label*>, CompareLabelPtr> processed;
    
    Label zero;
    zero.node = S;
    zero.reduced_cost = 0;
    zero.time_consumed = 0;
    zero.prefix = nullptr;

    rotulos[S].push_back(zero);
    unprocessed.push(&rotulos[S].back());

    while(!unprocessed.empty())
    {
        Label* Q = unprocessed.top();
        int last_node = Q->node;
        unprocessed.pop();
        if(!Q->ativo) continue;

        for (auto w : adj[last_node])
        {
            double total_time = Q->time_consumed + w.time;
            if(total_time <= maxTime) 
            {
                Label T; 
                T.node = w.no; 
                T.prefix = Q; 
                T.reduced_cost = Q->reduced_cost + w.reduced_cost; 
                T.time_consumed = total_time;
                if(!elementaryPath(T)) continue;
                tDominaOuDominado(w.no, T);

                if(T.ativo)
                {
                    rotulos[w.no].push_back(T);
                    unprocessed.push(&rotulos[w.no].back());
                }
            }
        }
        processed.push(Q);
    }

    cout << "======================\n";
    // Impressão dos rótulos que chegaram ao destino 
    for (Label l : rotulos[TOTAL - 1])
    {
        if (l.ativo && l.reduced_cost < 0)
        {
            cout << "Destino t -> custo: " << l.reduced_cost
                 << " | tempo: " << l.time_consumed << " | rota: ";

            stack<int> p;
            Label *aux = &l;
            while(aux != nullptr) 
            {
                p.push(aux->node);
                aux = aux->prefix;
            }

            while(!p.empty()) { cout << p.top() << " "; p.pop(); }
            cout << "\n";
        }
    }

    return 0;
}