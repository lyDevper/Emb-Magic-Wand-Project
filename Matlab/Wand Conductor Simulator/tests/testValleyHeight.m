function testValleyHeight()
%TESTVALLEYHEIGHT Check continuous minimum, orientation and discrete sampling.
config = wand.defaultConfig();
p = config.params;
[X,Y] = meshgrid(.5:3.5,3.5:-1:.5);
H = wand.conductor.valleyHeight(X,Y,[.5 3.5],p);
assert(H(1,1)==0 && all(H(:)>=0 & H(:)<=1));
H = wand.conductor.valleyHeight(X,Y,[2 2],p);
assert(isequal(H,flipud(H),fliplr(H)) && min(H(:))>0);
assert(wand.conductor.valleyHeight(2,2,[2 2],p)==0);
end
