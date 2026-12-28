#pragma once
#include <map>
#include <sstream>
#include <cctype>
#include <cstdlib>
struct J {
    enum Type{Object,Array,String,Number} type;
    map<string,J> object; vector<J> array; string str; double num=0;
    const J& get(const string& key)const{
        if(type!=Object||!object.count(key))throw runtime_error("Missing field: "+key);
        return object.at(key);
    }
    string asString()const{
        if(type!=String)throw runtime_error("Expected string");
        return str;
    }
    double asNumber()const{
        if(type!=Number||!isfinite(num))throw runtime_error("Expected finite number");
        return num;
    }
    Vec asVec()const{
        if(type!=Array||array.size()!=3)throw runtime_error("Expected 3 coordinates");
        return {array[0].asNumber(),array[1].asNumber(),array[2].asNumber()};
    }
};
class Parser {
    string s; size_t i=0;
    void ws(){while(i<s.size()&&isspace((unsigned char)s[i]))++i;}
    bool take(char c){ws();if(i<s.size()&&s[i]==c){++i;return true;}return false;}
    void need(char c){if(!take(c))throw runtime_error(string("Expected '")+c+"'");}
    string quoted(){
        need('"'); string out;
        while(i<s.size()){
            char c=s[i++];if(c=='"')return out;
            if(c=='\\'){
                if(i==s.size())break;
                c=s[i++];
                if(c=='n')c='\n';else if(c=='t')c='\t';else if(c=='r')c='\r';
                else if(c!='"'&&c!='\\'&&c!='/')throw runtime_error("Unsupported escape");
            }
            out+=c;
        }
        throw runtime_error("Unclosed string");
    }
    J value(){
        ws(); if(i==s.size())throw runtime_error("Unexpected end of JSON");
        J j{};
        if(take('{')){
            j.type=J::Object;
            if(!take('}')){do{string key=quoted();need(':');
                if(!j.object.emplace(key,value()).second)throw runtime_error("Duplicate key");
            }while(take(','));need('}');}
        }else if(take('[')){
            j.type=J::Array;
            if(!take(']')){do{j.array.push_back(value());}while(take(','));need(']');}
        }else if(s[i]=='"'){j.type=J::String;j.str=quoted();}
        else{
            j.type=J::Number;char* end=nullptr;
            const char* start=s.c_str()+i;j.num=strtod(start,&end);
            if(end==start||!isfinite(j.num))throw runtime_error("Invalid number");
            i+=size_t(end-start);
        }
        return j;
    }
public:
    explicit Parser(string txt):s(move(txt)){}
    J parse(){J j=value();ws();if(i!=s.size())throw runtime_error("Unexpected text");return j;}
};
J readJSON(const string& name){
    ifstream in(name);if(!in)throw runtime_error("Cannot open JSON");
    stringstream ss;ss<<in.rdbuf();return Parser(ss.str()).parse();
}
