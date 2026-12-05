function data = trace(logs,name)
% Convert vector or matrix timeseries to one row per time stamp.
ts = logs.getElement(name).Values;
count = numel(ts.Time);
if ts.IsTimeFirst
    values = reshape(ts.Data,count,[]);
else
    values = reshape(ts.Data,[],count).';
end
[data.Time,ix] = unique(ts.Time(:),'last');
data.Values = values(ix,:);
end
